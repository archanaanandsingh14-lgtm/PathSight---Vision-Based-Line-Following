"""CLI entrypoint for Vision-Based Line Following (plug-and-play camera, simulator, or web UI)."""

import argparse
import json
import math
import time
from pathlib import Path
from typing import Dict, List, Optional

import cv2
import numpy as np

from .config import AppConfig, MotorConfig, PIDConfig, SimulatorConfig
from .controller import VisionLineFollower
from .motor import DifferentialDriveMixer, list_serial_ports
from .pid import PIDController
from .simulator import TrackSimulator
from .vision import LineVisionProcessor


def list_available_cameras(max_index: int = 5) -> List[int]:
    """Probe camera indices 0..max_index-1 non-destructively."""
    available: List[int] = []
    for idx in range(max_index):
        cap = cv2.VideoCapture(idx)
        if cap.isOpened():
            ok, _ = cap.read()
            if ok:
                available.append(idx)
            cap.release()
    return available


def run_doctor(probe_cameras: bool = False) -> int:
    """Verify environment dependencies, serial ports, and vision/PID pipeline."""
    pyserial_ok = False
    try:
        import serial  # type: ignore  # noqa: F401

        pyserial_ok = True
    except ImportError:
        pyserial_ok = False

    ports = list_serial_ports()
    cameras = list_available_cameras(3) if probe_cameras else []

    sim = TrackSimulator(SimulatorConfig(track_name="circuit"))
    follower = VisionLineFollower(AppConfig())
    frame = sim.render_camera_frame(640, 480)
    step = follower.step(frame)
    follower.close()

    report = {
        "opencv_version": cv2.__version__,
        "numpy_version": np.__version__,
        "pyserial_installed": pyserial_ok,
        "detected_serial_ports": ports,
        "detected_cameras": cameras if probe_cameras else "skipped (pass --list-cameras to probe)",
        "pipeline_self_test": {
            "line_detected": step.vision.line_detected,
            "wire_payload": step.wire_payload,
            "status": "OK" if step.vision.line_detected else "FAIL",
        },
    }
    print(json.dumps(report, indent=2))
    return 0 if step.vision.line_detected else 1


def run_simulation_benchmark(
    track: str = "circuit",
    steps: int = 750,
    kp: Optional[float] = None,
    ki: Optional[float] = None,
    kd: Optional[float] = None,
    base_speed: Optional[int] = None,
    headless: bool = False,
    output_dir: Optional[Path] = None,
    app_config: Optional[AppConfig] = None,
) -> Dict[str, float]:
    """Execute closed-loop simulation and optionally save visual snapshots/metrics."""
    cfg = app_config or AppConfig()
    vision_cfg = cfg.vision
    pid_cfg = PIDConfig(
        kp=kp if kp is not None else cfg.pid.kp,
        ki=ki if ki is not None else cfg.pid.ki,
        kd=kd if kd is not None else cfg.pid.kd,
        output_limit=cfg.pid.output_limit,
        integral_limit=cfg.pid.integral_limit,
        derivative_alpha=cfg.pid.derivative_alpha,
    )
    motor_cfg = MotorConfig(
        base_speed=base_speed if base_speed is not None else cfg.motor.base_speed,
        max_pwm=cfg.motor.max_pwm,
        min_pwm=cfg.motor.min_pwm,
        turn_gain=cfg.motor.turn_gain,
        search_pwm=cfg.motor.search_pwm,
        slowdown_on_curve=cfg.motor.slowdown_on_curve,
    )
    sim_cfg = SimulatorConfig(
        track_name=track,
        robot_speed_px=cfg.simulator.robot_speed_px,
        max_angular_rate=cfg.simulator.max_angular_rate,
        camera_fov_width=cfg.simulator.camera_fov_width,
        camera_lookahead_px=cfg.simulator.camera_lookahead_px,
        shadow_intensity=cfg.simulator.shadow_intensity,
        noise_std=cfg.simulator.noise_std,
    )

    vision = LineVisionProcessor(vision_cfg)
    pid = PIDController(pid_cfg)
    mixer = DifferentialDriveMixer(motor_cfg)
    sim = TrackSimulator(sim_cfg)

    cte_history: List[float] = []
    detected_frames = 0
    proc_times_ms: List[float] = []

    sample_frame: Optional[np.ndarray] = None
    sample_minimap: Optional[np.ndarray] = None

    for step in range(steps):
        t0 = time.perf_counter()
        raw_frame = sim.render_camera_frame(
            vision_cfg.frame_width, vision_cfg.frame_height
        )
        vres = vision.process(raw_frame)
        pid_out = pid.compute(vres.combined_error, dt=1.0)
        cmd = mixer.mix(pid_out, vres.line_detected, vres.recovery_direction)
        sim.step_kinematics(cmd.left_pwm, cmd.right_pwm)
        dt_ms = (time.perf_counter() - t0) * 1000.0

        proc_times_ms.append(dt_ms)
        cte = sim.cross_track_error_px()
        cte_history.append(cte)
        if vres.line_detected:
            detected_frames += 1

        if step == steps // 3 or sample_frame is None:
            sample_frame = vres.annotated_frame.copy()
            cv2.rectangle(
                sample_frame,
                (0, vision_cfg.frame_height - 32),
                (290, vision_cfg.frame_height),
                (20, 24, 30),
                -1,
            )
            cv2.putText(
                sample_frame,
                f"PWM L:{cmd.left_pwm} R:{cmd.right_pwm} | CTE:{cte:.1f}px",
                (10, vision_cfg.frame_height - 10),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.50,
                (255, 255, 255),
                1,
                cv2.LINE_AA,
            )
        sample_minimap = sim.render_minimap((480, 360))

        if not headless:
            hud = np.hstack(
                [
                    vres.annotated_frame,
                    cv2.resize(sim.render_minimap((360, 480)), (360, 480)),
                ]
            )
            cv2.imshow("Project 10: Vision-Based Line Follower", hud)
            if cv2.waitKey(16) & 0xFF == ord("q"):
                break

    if not headless:
        cv2.destroyAllWindows()

    rms_cte = math.sqrt(sum(c * c for c in cte_history) / max(1, len(cte_history)))
    mean_cte = sum(cte_history) / max(1, len(cte_history))
    max_cte = max(cte_history) if cte_history else 0.0
    detection_rate = (detected_frames / max(1, len(cte_history))) * 100.0
    avg_ms = sum(proc_times_ms) / max(1, len(proc_times_ms))

    metrics = {
        "track": track,
        "steps": len(cte_history),
        "rms_cte_px": round(rms_cte, 2),
        "mean_cte_px": round(mean_cte, 2),
        "max_cte_px": round(max_cte, 2),
        "detection_rate_pct": round(detection_rate, 2),
        "avg_latency_ms": round(avg_ms, 2),
        "approx_fps": round(1000.0 / max(0.01, avg_ms), 1),
    }

    if output_dir is not None:
        output_dir.mkdir(parents=True, exist_ok=True)
        if sample_frame is not None:
            cv2.imwrite(str(output_dir / f"{track}_hud.png"), sample_frame)
        if sample_minimap is not None:
            cv2.imwrite(str(output_dir / f"{track}_minimap.png"), sample_minimap)
        with open(output_dir / f"{track}_metrics.json", "w", encoding="utf-8") as f:
            json.dump({"metrics": metrics, "cte_history": cte_history}, f, indent=2)

    return metrics


def run_camera_or_video(
    source: str,
    app_config: AppConfig,
    headless: bool,
) -> None:
    """Run plug-and-play vision line following on a webcam index or video file."""
    cap_source = int(source) if source.isdigit() else source
    cap = cv2.VideoCapture(cap_source)
    if not cap.isOpened():
        raise RuntimeError(f"Unable to open video source: {source}")

    with VisionLineFollower(app_config) as follower:
        if app_config.motor.serial_port:
            status = (
                f"CONNECTED ({follower.bridge.port})"
                if follower.bridge.connected
                else f"DRY-RUN (port '{app_config.motor.serial_port}' unavailable)"
            )
            print(f"[Serial] {status}")

        try:
            while True:
                ok, frame = cap.read()
                if not ok:
                    break
                step = follower.step(frame, dt=1.0)

                if not headless:
                    vis = step.vision.annotated_frame
                    cv2.rectangle(
                        vis,
                        (0, vis.shape[0] - 32),
                        (290, vis.shape[0]),
                        (20, 24, 30),
                        -1,
                    )
                    cv2.putText(
                        vis,
                        f"{step.wire_payload} | mode={step.motor.mode}",
                        (10, vis.shape[0] - 10),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.52,
                        (255, 255, 255),
                        1,
                        cv2.LINE_AA,
                    )
                    cv2.imshow("Vision-Based Line Follower", vis)
                    if cv2.waitKey(1) & 0xFF == ord("q"):
                        break
        finally:
            cap.release()
            if not headless:
                cv2.destroyAllWindows()


def parse_args() -> argparse.Namespace:
    defaults = AppConfig()
    parser = argparse.ArgumentParser(
        description="Project 10: Vision-Based Line Following Controller & Simulator"
    )
    parser.add_argument(
        "--doctor",
        action="store_true",
        help="Run plug-and-play environment, serial, and self-test diagnostics",
    )
    parser.add_argument(
        "--list-cameras",
        action="store_true",
        help="Probe and list connected camera indices",
    )
    parser.add_argument(
        "--config",
        default="",
        help="Path to JSON configuration file",
    )
    parser.add_argument(
        "--save-config",
        default="",
        help="Save effective configuration to JSON file and exit",
    )
    parser.add_argument(
        "--simulate",
        action="store_true",
        help="Run built-in closed-loop track simulator",
    )
    parser.add_argument(
        "--serve",
        action="store_true",
        help="Start live interactive Web Presentation & PID Tuning Dashboard",
    )
    parser.add_argument(
        "--host", default="127.0.0.1", help="Dashboard server host (default: 127.0.0.1)"
    )
    parser.add_argument(
        "--port", type=int, default=8080, help="Dashboard server port (default: 8080)"
    )
    parser.add_argument(
        "--track",
        default=defaults.simulator.track_name,
        choices=["oval", "circuit", "hairpin", "dashed"],
        help="Simulator track preset",
    )
    parser.add_argument("--steps", type=int, default=750, help="Simulation steps")
    parser.add_argument("--source", default="0", help="Webcam index or video path")
    parser.add_argument("--kp", type=float, default=None, help="PID proportional gain")
    parser.add_argument("--ki", type=float, default=None, help="PID integral gain")
    parser.add_argument("--kd", type=float, default=None, help="PID derivative gain")
    parser.add_argument("--speed", type=int, default=None, help="Base motor PWM [0..255]")
    parser.add_argument(
        "--polarity",
        default=None,
        choices=["dark", "light"],
        help="Track line polarity",
    )
    parser.add_argument(
        "--serial",
        default=None,
        help="Serial port e.g. /dev/ttyUSB0, /dev/cu.usbserial-110, or 'auto'",
    )
    parser.add_argument(
        "--no-warp", action="store_true", help="Disable bird's-eye perspective warp"
    )
    parser.add_argument(
        "--headless", action="store_true", help="Run without OpenCV GUI window"
    )
    parser.add_argument(
        "--output-dir",
        default="",
        help="Optional directory to save annotated snapshots and JSON metrics",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()

    if args.list_cameras and not args.doctor:
        print(json.dumps({"cameras": list_available_cameras(5)}, indent=2))
        return

    if args.doctor:
        raise SystemExit(run_doctor(probe_cameras=args.list_cameras))

    cfg = AppConfig.load_json(Path(args.config)) if args.config else AppConfig()
    if args.kp is not None:
        cfg.pid.kp = args.kp
    if args.ki is not None:
        cfg.pid.ki = args.ki
    if args.kd is not None:
        cfg.pid.kd = args.kd
    if args.speed is not None:
        cfg.motor.base_speed = args.speed
    if args.polarity is not None:
        cfg.vision.line_polarity = args.polarity
    if args.serial is not None:
        cfg.motor.serial_port = args.serial
    if args.no_warp:
        cfg.vision.use_perspective_warp = False
    cfg.simulator.track_name = args.track

    if args.save_config:
        out_cfg = Path(args.save_config)
        cfg.save_json(out_cfg)
        print(f"Saved configuration to {out_cfg}")
        return

    if args.serve:
        from .server import run_server

        run_server(host=args.host, port=args.port)
        return

    if args.simulate:
        out = Path(args.output_dir) if args.output_dir else None
        metrics = run_simulation_benchmark(
            track=args.track,
            steps=args.steps,
            kp=args.kp,
            ki=args.ki,
            kd=args.kd,
            base_speed=args.speed,
            headless=args.headless,
            output_dir=out,
            app_config=cfg,
        )
        print(json.dumps(metrics, indent=2))
        return

    run_camera_or_video(
        source=args.source,
        app_config=cfg,
        headless=args.headless,
    )


if __name__ == "__main__":
    main()

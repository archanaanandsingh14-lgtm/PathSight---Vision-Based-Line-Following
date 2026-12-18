"""CLI entrypoint for Vision-Based Line Following (live camera, video, or simulator)."""

import argparse
import json
import math
import time
from pathlib import Path
from typing import Dict, List, Optional

import cv2
import numpy as np

from .config import MotorConfig, PIDConfig, SimulatorConfig, VisionConfig
from .motor import DifferentialDriveMixer, SerialMotorBridge
from .pid import PIDController
from .simulator import TrackSimulator
from .vision import LineVisionProcessor


def run_simulation_benchmark(
    track: str = "circuit",
    steps: int = 450,
    kp: float = 1.15,
    ki: float = 0.04,
    kd: float = 0.28,
    base_speed: int = 155,
    headless: bool = False,
    output_dir: Optional[Path] = None,
) -> Dict[str, float]:
    """Execute closed-loop simulation and optionally save visual snapshots/metrics."""
    vision_cfg = VisionConfig(use_perspective_warp=True)
    pid_cfg = PIDConfig(kp=kp, ki=ki, kd=kd)
    motor_cfg = MotorConfig(base_speed=base_speed)
    sim_cfg = SimulatorConfig(track_name=track)

    vision = LineVisionProcessor(vision_cfg)
    pid = PIDController(pid_cfg)
    mixer = DifferentialDriveMixer(motor_cfg)
    sim = TrackSimulator(sim_cfg)

    cte_history: List[float] = []
    err_history: List[float] = []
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
        err_history.append(vres.combined_error)
        if vres.line_detected:
            detected_frames += 1

        if step == steps // 3 or sample_frame is None:
            sample_frame = vres.annotated_frame.copy()
            cv2.putText(
                sample_frame,
                f"PWM L:{cmd.left_pwm} R:{cmd.right_pwm} | CTE:{cte:.1f}px",
                (10, vision_cfg.frame_height - 14),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.52,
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
    kp: float,
    ki: float,
    kd: float,
    base_speed: int,
    serial_port: str,
    polarity: str,
    no_warp: bool,
    headless: bool,
) -> None:
    """Run vision-based line following on a webcam index or video file."""
    cap_source = int(source) if source.isdigit() else source
    cap = cv2.VideoCapture(cap_source)
    if not cap.isOpened():
        raise RuntimeError(f"Unable to open video source: {source}")

    vision = LineVisionProcessor(
        VisionConfig(line_polarity=polarity, use_perspective_warp=not no_warp)
    )
    pid = PIDController(PIDConfig(kp=kp, ki=ki, kd=kd))
    mixer = DifferentialDriveMixer(MotorConfig(base_speed=base_speed))
    bridge = SerialMotorBridge(port=serial_port)

    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            vres = vision.process(frame)
            pid_out = pid.compute(vres.combined_error, dt=1.0)
            cmd = mixer.mix(pid_out, vres.line_detected, vres.recovery_direction)
            wire = bridge.send(cmd)

            if not headless:
                vis = vres.annotated_frame
                cv2.putText(
                    vis,
                    f"{wire} | mode={cmd.mode}",
                    (10, vis.shape[0] - 14),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.55,
                    (255, 255, 255),
                    1,
                    cv2.LINE_AA,
                )
                cv2.imshow("Vision-Based Line Follower", vis)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
    finally:
        bridge.stop()
        cap.release()
        if not headless:
            cv2.destroyAllWindows()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Project 10: Vision-Based Line Following Controller & Simulator"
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
        default="circuit",
        choices=["oval", "circuit", "hairpin", "dashed"],
        help="Simulator track preset",
    )
    parser.add_argument("--steps", type=int, default=450, help="Simulation steps")
    parser.add_argument("--source", default="0", help="Webcam index or video path")
    parser.add_argument("--kp", type=float, default=1.15, help="PID proportional gain")
    parser.add_argument("--ki", type=float, default=0.04, help="PID integral gain")
    parser.add_argument("--kd", type=float, default=0.28, help="PID derivative gain")
    parser.add_argument(
        "--speed", type=int, default=155, help="Base motor PWM [0..255]"
    )
    parser.add_argument(
        "--polarity",
        default="dark",
        choices=["dark", "light"],
        help="Track line polarity",
    )
    parser.add_argument("--serial", default="", help="Serial port e.g. /dev/ttyUSB0")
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
        )
        print(json.dumps(metrics, indent=2))
        return

    run_camera_or_video(
        source=args.source,
        kp=args.kp,
        ki=args.ki,
        kd=args.kd,
        base_speed=args.speed,
        serial_port=args.serial,
        polarity=args.polarity,
        no_warp=args.no_warp,
        headless=args.headless,
    )


if __name__ == "__main__":
    main()

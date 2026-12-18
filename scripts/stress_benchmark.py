"""Run 12 randomized full-lap stress simulations per track (48 total runs)."""

import json
import math
import sys
from pathlib import Path
from typing import Dict, List

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from src.config import MotorConfig, PIDConfig, SimulatorConfig, VisionConfig
from src.motor import DifferentialDriveMixer
from src.pid import PIDController
from src.simulator import TrackSimulator
from src.vision import LineVisionProcessor


def run_single_stress_trial(
    track: str,
    seed: int,
    base_speed: int,
    shadow: float,
    noise: float,
    init_lat_offset: float,
    init_heading_offset: float,
    steps: int = 750,
) -> Dict[str, float]:
    vision_cfg = VisionConfig(use_perspective_warp=True)
    pid_cfg = PIDConfig()
    motor_cfg = MotorConfig(base_speed=base_speed)
    sim_cfg = SimulatorConfig(
        track_name=track,
        shadow_intensity=shadow,
        noise_std=noise,
    )

    vision = LineVisionProcessor(vision_cfg)
    pid = PIDController(pid_cfg)
    mixer = DifferentialDriveMixer(motor_cfg)
    sim = TrackSimulator(sim_cfg)
    sim._rng = np.random.default_rng(seed)

    # Perturb starting pose laterally and angularly to stress-test convergence
    sim.pose.x += init_lat_offset * math.sin(sim.pose.theta)
    sim.pose.y -= init_lat_offset * math.cos(sim.pose.theta)
    sim.pose.theta += init_heading_offset

    ctes: List[float] = []
    detected = 0
    visited_sectors = set()
    wps = np.array(sim.waypoints, dtype=np.float32)

    for _ in range(steps):
        frame = sim.render_camera_frame(vision_cfg.frame_width, vision_cfg.frame_height)
        vres = vision.process(frame)
        out = pid.compute(vres.combined_error, dt=1.0)
        cmd = mixer.mix(out, vres.line_detected, vres.recovery_direction)
        sim.step_kinematics(cmd.left_pwm, cmd.right_pwm)

        cte = sim.cross_track_error_px()
        ctes.append(cte)
        if vres.line_detected:
            detected += 1

        # Track which of 16 track sectors the robot actually traversed (catches shortcuts!)
        nearest_idx = int(
            np.argmin((wps[:, 0] - sim.pose.x) ** 2 + (wps[:, 1] - sim.pose.y) ** 2)
        )
        visited_sectors.add((nearest_idx * 16) // len(wps))

    rms_cte = math.sqrt(sum(c * c for c in ctes) / len(ctes))
    return {
        "rms_cte_px": round(rms_cte, 2),
        "max_cte_px": round(max(ctes), 2),
        "detection_pct": round(100.0 * detected / len(ctes), 2),
        "sector_coverage_pct": round(100.0 * len(visited_sectors) / 16.0, 1),
    }


def main() -> None:
    rng = np.random.default_rng(2026)
    tracks = ["oval", "circuit", "hairpin", "dashed"]
    report = {}

    for track in tracks:
        trials = []
        for idx in range(12):
            trial = run_single_stress_trial(
                track=track,
                seed=1000 + idx,
                base_speed=int(rng.integers(125, 180)),
                shadow=float(rng.uniform(0.0, 0.45)),
                noise=float(rng.uniform(2.0, 12.0)),
                init_lat_offset=float(rng.uniform(-16.0, 16.0)),
                init_heading_offset=float(rng.uniform(-0.18, 0.18)),
                steps=800,
            )
            trials.append(trial)

        report[track] = {
            "runs": len(trials),
            "avg_rms_cte_px": round(sum(t["rms_cte_px"] for t in trials) / len(trials), 2),
            "worst_max_cte_px": round(max(t["max_cte_px"] for t in trials), 2),
            "min_detection_pct": round(min(t["detection_pct"] for t in trials), 2),
            "min_sector_coverage_pct": round(
                min(t["sector_coverage_pct"] for t in trials), 1
            ),
            "trials": trials,
        }

    out_path = Path(__file__).resolve().parent.parent / "docs" / "images" / "stress_test_48_runs.json"
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with open(out_path, "w", encoding="utf-8") as f:
        json.dump(report, f, indent=2)

    for track, summary in report.items():
        print(
            f"{track:8s} | runs={summary['runs']} | avg_rms={summary['avg_rms_cte_px']:5.2f}px | "
            f"worst_max={summary['worst_max_cte_px']:5.2f}px | min_det={summary['min_detection_pct']:6.2f}% | "
            f"min_cov={summary['min_sector_coverage_pct']:5.1f}%"
        )


if __name__ == "__main__":
    main()

"""Configuration dataclasses and JSON persistence for plug-and-play setup."""

import json
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Tuple


@dataclass
class PIDConfig:
    """Tunable gains and limits for the steering PID controller."""

    kp: float = 1.35
    ki: float = 0.03
    kd: float = 0.32
    output_limit: float = 1.0
    integral_limit: float = 0.4
    derivative_alpha: float = 0.35  # Low-pass smoothing factor in (0, 1]


@dataclass
class VisionConfig:
    """Computer vision pipeline parameters."""

    frame_width: int = 640
    frame_height: int = 480
    line_polarity: str = "dark"  # "dark" (black tape on white) or "light" (white tape on dark)
    use_perspective_warp: bool = True
    use_clahe: bool = True
    blur_kernel: int = 5
    adaptive_block_size: int = 121
    adaptive_c: int = 12
    morph_kernel_size: int = 5
    min_contour_area: float = 180.0
    # Normalized ROI horizontal bands: (y_start_frac, y_end_frac, weight)
    roi_bands: List[Tuple[float, float, float]] = field(
        default_factory=lambda: [
            (0.46, 0.62, 0.20),  # Far lookahead
            (0.62, 0.79, 0.35),  # Mid lookahead
            (0.79, 0.96, 0.45),  # Near field (anchor)
        ]
    )
    heading_weight: float = 0.22  # Blend factor between lateral offset and line angle


@dataclass
class MotorConfig:
    """Differential drive mixing and serial output settings."""

    base_speed: int = 155  # Base PWM in [0, 255]
    max_pwm: int = 255
    min_pwm: int = -255
    turn_gain: float = 175.0  # Max differential delta per unit PID output
    search_pwm: int = 115  # Spin-in-place speed when line is lost
    slowdown_on_curve: float = 0.52  # Slow forward speed on sharp turns for tight cornering
    serial_port: str = ""
    baud_rate: int = 115200


@dataclass
class SimulatorConfig:
    """Closed-loop kinematic track simulator settings."""

    track_name: str = "circuit"  # "oval", "circuit", "hairpin", "dashed"
    robot_speed_px: float = 4.2
    max_angular_rate: float = 0.13  # rad/frame at full steering
    camera_fov_width: int = 175
    camera_lookahead_px: int = 85
    shadow_intensity: float = 0.22  # Simulated uneven lighting [0.0, 0.6]
    noise_std: float = 6.0  # Camera sensor Gaussian noise


@dataclass
class AppConfig:
    """Top-level configuration bundle for plug-and-play deployment."""

    vision: VisionConfig = field(default_factory=VisionConfig)
    pid: PIDConfig = field(default_factory=PIDConfig)
    motor: MotorConfig = field(default_factory=MotorConfig)
    simulator: SimulatorConfig = field(default_factory=SimulatorConfig)

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)

    def save_json(self, path: Path) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        with open(path, "w", encoding="utf-8") as f:
            json.dump(self.to_dict(), f, indent=2)

    @classmethod
    def load_json(cls, path: Path) -> "AppConfig":
        with open(path, "r", encoding="utf-8") as f:
            raw = json.load(f)
        v_raw = dict(raw.get("vision", {}))
        if "roi_bands" in v_raw:
            v_raw["roi_bands"] = [tuple(b) for b in v_raw["roi_bands"]]
        return cls(
            vision=VisionConfig(**v_raw),
            pid=PIDConfig(**raw.get("pid", {})),
            motor=MotorConfig(**raw.get("motor", {})),
            simulator=SimulatorConfig(**raw.get("simulator", {})),
        )

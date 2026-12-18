"""Configuration dataclasses for the vision-based line following system."""

from dataclasses import dataclass, field
from typing import List, Tuple


@dataclass
class PIDConfig:
    """Tunable gains and limits for the steering PID controller."""

    kp: float = 1.15
    ki: float = 0.04
    kd: float = 0.28
    output_limit: float = 1.0
    integral_limit: float = 0.5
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
    adaptive_block_size: int = 31
    adaptive_c: int = 10
    morph_kernel_size: int = 5
    min_contour_area: float = 180.0
    # Normalized ROI horizontal bands: (y_start_frac, y_end_frac, weight)
    roi_bands: List[Tuple[float, float, float]] = field(
        default_factory=lambda: [
            (0.45, 0.62, 0.25),  # Far lookahead
            (0.62, 0.80, 0.35),  # Mid lookahead
            (0.80, 0.96, 0.40),  # Near field
        ]
    )
    heading_weight: float = 0.25  # Blend factor between lateral offset and line angle


@dataclass
class MotorConfig:
    """Differential drive mixing and serial output settings."""

    base_speed: int = 155  # Base PWM in [0, 255]
    max_pwm: int = 255
    min_pwm: int = -255
    turn_gain: float = 140.0  # Max differential delta per unit PID output
    search_pwm: int = 110  # Spin-in-place speed when line is lost
    slowdown_on_curve: float = 0.30  # Reduce forward speed up to 30% on sharp turns
    serial_port: str = ""
    baud_rate: int = 115200


@dataclass
class SimulatorConfig:
    """Closed-loop kinematic track simulator settings."""

    track_name: str = "circuit"  # "oval", "circuit", "hairpin", "dashed"
    robot_speed_px: float = 4.2
    max_angular_rate: float = 0.11  # rad/frame at full steering
    camera_fov_width: int = 210
    camera_lookahead_px: int = 115
    shadow_intensity: float = 0.22  # Simulated uneven lighting [0.0, 0.6]
    noise_std: float = 6.0  # Camera sensor Gaussian noise

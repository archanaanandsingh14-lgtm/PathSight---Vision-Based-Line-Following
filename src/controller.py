"""Plug-and-play VisionLineFollower facade combining vision, PID, mixer, and serial."""

from dataclasses import dataclass
from typing import Optional

import numpy as np

from .config import AppConfig
from .motor import DifferentialDriveMixer, MotorCommand, SerialMotorBridge
from .pid import PIDController, PIDTelemetry
from .vision import LineVisionProcessor, VisionResult


@dataclass
class StepOutput:
    """Complete per-frame control output and diagnostics."""

    vision: VisionResult
    pid: PIDTelemetry
    motor: MotorCommand
    wire_payload: str


class VisionLineFollower:
    """Single-object plug-and-play controller for real hardware or simulation."""

    def __init__(self, config: Optional[AppConfig] = None) -> None:
        self.config = config or AppConfig()
        self.vision = LineVisionProcessor(self.config.vision)
        self.pid = PIDController(self.config.pid)
        self.mixer = DifferentialDriveMixer(self.config.motor)
        self.bridge = SerialMotorBridge(
            port=self.config.motor.serial_port,
            baud_rate=self.config.motor.baud_rate,
        )

    def reset(self) -> None:
        """Reset vision memory and PID state."""
        self.vision.reset()
        self.pid.reset()

    def step(self, frame: np.ndarray, dt: float = 1.0) -> StepOutput:
        """Process one BGR frame, compute PID steering, mix PWMs, and send over serial."""
        vres = self.vision.process(frame)
        pid_out = self.pid.compute(vres.combined_error, dt=dt)
        cmd = self.mixer.mix(pid_out, vres.line_detected, vres.recovery_direction)
        wire = self.bridge.send(cmd)
        return StepOutput(
            vision=vres,
            pid=self.pid.last_telemetry,
            motor=cmd,
            wire_payload=wire,
        )

    def close(self) -> None:
        """Safely halt motors and close serial connection."""
        self.bridge.stop()

    def __enter__(self) -> "VisionLineFollower":
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

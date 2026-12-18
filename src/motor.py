"""Differential drive motor mixer and optional serial bridge."""

from dataclasses import dataclass
from typing import Optional

from .config import MotorConfig


@dataclass
class MotorCommand:
    """Left/right wheel PWM command and telemetry."""

    left_pwm: int
    right_pwm: int
    steering: float
    mode: str  # "track" or "search"


class DifferentialDriveMixer:
    """Maps normalized PID steering output to differential wheel PWMs."""

    def __init__(self, config: Optional[MotorConfig] = None) -> None:
        self.config = config or MotorConfig()

    def mix(
        self, pid_output: float, line_detected: bool, recovery_direction: int
    ) -> MotorCommand:
        """Compute clamped left/right PWM values in [-255, 255]."""
        if not line_detected:
            sp = int(abs(self.config.search_pwm))
            if recovery_direction >= 0:
                return MotorCommand(left_pwm=sp, right_pwm=-sp, steering=1.0, mode="search")
            return MotorCommand(left_pwm=-sp, right_pwm=sp, steering=-1.0, mode="search")

        steer = max(-1.0, min(1.0, float(pid_output)))
        # Reduce forward speed smoothly during sharp turns to improve cornering grip
        speed_scale = 1.0 - min(0.75, abs(steer) * self.config.slowdown_on_curve)
        forward = self.config.base_speed * speed_scale
        delta = steer * self.config.turn_gain

        left_raw = int(round(forward + delta))
        right_raw = int(round(forward - delta))

        left_pwm = max(self.config.min_pwm, min(self.config.max_pwm, left_raw))
        right_pwm = max(self.config.min_pwm, min(self.config.max_pwm, right_raw))

        return MotorCommand(
            left_pwm=left_pwm,
            right_pwm=right_pwm,
            steering=steer,
            mode="track",
        )


class SerialMotorBridge:
    """Sends `L:<left>,R:<right>\\n` commands over UART, falling back safely to dry-run."""

    def __init__(self, port: str = "", baud_rate: int = 115200) -> None:
        self.port = port
        self.baud_rate = baud_rate
        self._serial = None
        self.connected = False

        if port:
            self._connect(port, baud_rate)

    def _connect(self, port: str, baud_rate: int) -> None:
        try:
            import serial  # type: ignore

            self._serial = serial.Serial(port, baud_rate, timeout=0.05)
            self.connected = True
        except Exception:
            self._serial = None
            self.connected = False

    def send(self, command: MotorCommand) -> str:
        """Format and transmit motor command; returns wire payload string."""
        payload = f"L:{command.left_pwm},R:{command.right_pwm}\n"
        if self._serial is not None and self.connected:
            try:
                self._serial.write(payload.encode("ascii"))
            except Exception:
                self.connected = False
        return payload.strip()

    def stop(self) -> None:
        """Send zero-PWM stop command and close port if open."""
        self.send(MotorCommand(0, 0, 0.0, "stop"))
        if self._serial is not None:
            try:
                self._serial.close()
            except Exception:
                pass
            self._serial = None
            self.connected = False

"""PID steering controller with anti-windup and filtered derivative."""

from dataclasses import dataclass
from typing import Optional

from .config import PIDConfig


@dataclass
class PIDTelemetry:
    """Snapshot of internal PID terms for diagnostics and tuning."""

    error: float
    p_term: float
    i_term: float
    d_term: float
    output: float


class PIDController:
    """Discrete-time PID controller tailored for vision-based line steering."""

    def __init__(self, config: Optional[PIDConfig] = None) -> None:
        self.config = config or PIDConfig()
        self._integral: float = 0.0
        self._prev_error: Optional[float] = None
        self._filtered_derivative: float = 0.0
        self.last_telemetry = PIDTelemetry(0.0, 0.0, 0.0, 0.0, 0.0)

    def reset(self) -> None:
        """Clear accumulated integral and derivative state."""
        self._integral = 0.0
        self._prev_error = None
        self._filtered_derivative = 0.0
        self.last_telemetry = PIDTelemetry(0.0, 0.0, 0.0, 0.0, 0.0)

    def update_gains(self, kp: float, ki: float, kd: float) -> None:
        """Update PID gains dynamically (e.g., from live tuning sliders)."""
        self.config.kp = float(kp)
        self.config.ki = float(ki)
        self.config.kd = float(kd)

    def compute(self, error: float, dt: float = 1.0) -> float:
        """Compute bounded control output for normalized tracking error."""
        if dt <= 0.0:
            dt = 1.0

        p_term = self.config.kp * error

        self._integral += error * dt
        lim_i = abs(self.config.integral_limit)
        self._integral = max(-lim_i, min(lim_i, self._integral))
        i_term = self.config.ki * self._integral

        if self._prev_error is None:
            raw_deriv = 0.0
        else:
            raw_deriv = (error - self._prev_error) / dt
        self._prev_error = error

        alpha = max(0.01, min(1.0, self.config.derivative_alpha))
        self._filtered_derivative = (
            alpha * raw_deriv + (1.0 - alpha) * self._filtered_derivative
        )
        d_term = self.config.kd * self._filtered_derivative

        raw_output = p_term + i_term + d_term
        lim_out = abs(self.config.output_limit)
        output = max(-lim_out, min(lim_out, raw_output))

        self.last_telemetry = PIDTelemetry(
            error=error,
            p_term=p_term,
            i_term=i_term,
            d_term=d_term,
            output=output,
        )
        return output

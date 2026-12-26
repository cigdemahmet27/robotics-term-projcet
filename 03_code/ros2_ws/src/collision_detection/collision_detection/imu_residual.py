"""Residual estimation helpers for the provisional C1 detector."""

from typing import Optional, Sequence, Tuple


Vector = Tuple[float, float, float]


def corrected_acceleration(
    acceleration: Sequence[float], gravity: float = 9.80665
) -> Vector:
    """Remove gravity from the body-frame z acceleration."""
    if len(acceleration) != 3:
        raise ValueError("acceleration must contain exactly three values")
    return (
        float(acceleration[0]),
        float(acceleration[1]),
        float(acceleration[2]) - gravity,
    )


class ResponseModel:
    """Small initial controller-response model.

    The model predicts acceleration from velocity error. Its gain is a
    provisional parameter and should later be fitted on collision-free logs.
    """

    def __init__(self, gain: float = 2.0) -> None:
        if gain < 0.0:
            raise ValueError("gain cannot be negative")
        self.gain = gain

    def predict(
        self,
        commanded_velocity: Optional[Sequence[float]],
        measured_velocity: Optional[Sequence[float]],
    ) -> Vector:
        if commanded_velocity is None or measured_velocity is None:
            return 0.0, 0.0, 0.0
        if len(commanded_velocity) != 3 or len(measured_velocity) != 3:
            raise ValueError("velocity vectors must contain exactly three values")
        return tuple(
            self.gain * (float(commanded_velocity[i]) - float(measured_velocity[i]))
            for i in range(3)
        )

    def residual(
        self,
        acceleration: Sequence[float],
        commanded_velocity: Optional[Sequence[float]],
        measured_velocity: Optional[Sequence[float]],
        gravity: float = 9.80665,
    ) -> Vector:
        corrected = corrected_acceleration(acceleration, gravity)
        predicted = self.predict(commanded_velocity, measured_velocity)
        return tuple(corrected[i] - predicted[i] for i in range(3))

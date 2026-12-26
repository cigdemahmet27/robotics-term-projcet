"""Split-conformal threshold calibration for C1 scores."""

import math
from typing import Iterable, List


class ConformalCalibrator:
    """Calibrate a score threshold from collision-free decisions."""

    def __init__(self, alpha: float = 1.0e-3) -> None:
        if not 0.0 < alpha < 1.0:
            raise ValueError("alpha must be between zero and one")
        self.alpha = alpha
        self.threshold = math.inf

    def fit(self, non_collision_scores: Iterable[float]) -> float:
        scores: List[float] = sorted(float(score) for score in non_collision_scores)
        if not scores:
            raise ValueError("at least one calibration score is required")

        rank = math.ceil((len(scores) + 1) * (1.0 - self.alpha))
        rank = min(max(rank, 1), len(scores))
        self.threshold = scores[rank - 1]
        return self.threshold

    def is_alarm(self, score: float) -> bool:
        return float(score) >= self.threshold

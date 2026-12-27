"""C1 with the logistic regression of the proposal as impact channel (additional experiment, 27.12.2026).

One decision per 0.1 s from the maximum of 7 features, as in training. The stall channel, the lockout
and the direction (largest residual of the interval) stay as in C1. The model file has mu, sd, w and threshold."""
import json
from math import exp, log1p, sqrt  # noqa: F401

from collision_detection.c1_detector import C1Detection, C1Detector, _norm, _unit

STEP = 0.1


class LearnedC1Detector(C1Detector):
    def __init__(self, model, **kw):
        super().__init__(impact_threshold=1e9, **kw)
        m = json.load(open(model)) if isinstance(model, str) else model
        self.mu, self.sd, self.w, self.logit_threshold = m["mu"], m["sd"], m["w"], m["threshold"]
        self.bin, self.peak, self.res, self.prev, self.last_logit = None, [0.0] * 7, (0.0, None), None, None
        self.world_speed = None                       # horizontal speed in the world frame, set by the node

    def update(self, timestamp, acceleration, angular_velocity, commanded_velocity=None, measured_velocity=None):
        det = super().update(timestamp, acceleration, angular_velocity, commanded_velocity, measured_velocity)
        a = (acceleration[0], acceleration[1], acceleration[2] - self.gravity)
        jerk = 0.0
        if self.prev is not None:
            jerk = _norm(a[i] - self.prev[1][i] for i in range(3)) / max(timestamp - self.prev[0], 1e-3)
        self.prev = (timestamp, a)
        self.last_logit, done = None, None
        k = int(timestamp / STEP)
        if self.bin is not None and k != self.bin and commanded_velocity is not None and measured_velocity is not None:
            self.last_logit = self.w[0] + sum(w * (log1p(abs(p)) - m) / s for w, p, m, s in zip(self.w[1:], self.peak, self.mu, self.sd))
            done = self.res[1]
        if k != self.bin:
            self.bin, self.peak, self.res = k, [0.0] * 7, (0.0, None)
        speed = self.world_speed if self.world_speed is not None else _norm(measured_velocity[:2] if measured_velocity is not None else (0, 0))
        f = (_norm(a), jerk, _norm(angular_velocity), _norm(a[:2]), self.last_stall_score if self.last_stall_ready else 0.0,
             _norm(commanded_velocity[:2] if commanded_velocity is not None else (0, 0)), speed)
        self.peak = [max(p, x) for p, x in zip(self.peak, f)]
        if f[0] >= self.res[0]:
            self.res = (f[0], a)
        if det is not None:                           # stall alarm of C1
            return det
        if self.last_logit is None or self.last_logit < self.logit_threshold or done is None:
            return None
        if self._last_alarm_time is not None and timestamp - self._last_alarm_time < self.lockout_seconds:
            return None
        self._last_alarm_time = self._stall_start = timestamp
        self._stall_history.clear()
        return C1Detection(score=self.last_logit, channel="impact", direction=_unit(done))

"""Filter over ground-point measurements of the (static) target. See docs/PLAN.md, Estimation.

A 2D Kalman filter on a constant position with the same variance on N and E.
With process_noise = 0 it is exactly the inverse-variance weighted mean; a
small process noise lets it follow slow EKF drift in local NED.
"""
from dataclasses import dataclass
import math

import numpy as np


@dataclass
class FilterParams:
    gate_sigma: float = 3.0       # reject measurements further than this many sigma
    n_valid: int = 5              # accepted measurements before the estimate is valid
    reset_after: int = 5          # consecutive rejections that restart the filter
    process_noise: float = 0.01   # m^2/s, random-walk variance growth per axis


class TargetFilter:
    def __init__(self, params=None):
        self.p = params or FilterParams()
        self.reset()

    def reset(self):
        self.x = None          # (N, E)
        self.var = math.inf    # per-axis variance, m^2
        self.t_us = None       # PX4 time of the last accepted measurement
        self.n_accepted = 0
        self.n_rejected = 0
        self._consecutive_rejects = 0

    @property
    def valid(self):
        return self.x is not None and self.n_accepted >= self.p.n_valid

    @property
    def std(self):
        return math.sqrt(self.var)

    def _predicted_var(self, t_us):
        dt = max(t_us - self.t_us, 0) * 1e-6
        return self.var + self.p.process_noise * dt

    def update(self, z, sigma, t_us):
        """Add one measurement z = (N, E) with 1-sigma error sigma (m) at PX4 time t_us.

        Returns True if it was accepted. After reset_after rejections in a row the
        filter restarts from this measurement and the estimate is invalid again.
        """
        z = np.asarray(z, float)[:2]
        r = sigma ** 2
        if self.x is None:
            self._init(z, r, t_us)
            return True

        var = self._predicted_var(t_us)
        s = var + r
        if np.linalg.norm(z - self.x) > self.p.gate_sigma * math.sqrt(s):
            self.n_rejected += 1
            self._consecutive_rejects += 1
            if self._consecutive_rejects >= self.p.reset_after:
                self.reset()
                self._init(z, r, t_us)
            return False

        k = var / s
        self.x = self.x + k * (z - self.x)
        self.var = (1 - k) * var
        self.t_us = max(self.t_us, t_us)
        self.n_accepted += 1
        self._consecutive_rejects = 0
        return True

    def _init(self, z, r, t_us):
        self.x = z
        self.var = r
        self.t_us = t_us
        self.n_accepted = 1
        self._consecutive_rejects = 0

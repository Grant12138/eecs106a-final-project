"""Short history of PX4 attitude and position, interpolated to a detection's exposure time.

Times are PX4 microseconds (px4_msgs timestamp_sample).
"""
import bisect
from collections import deque

import numpy as np

from landing_perception.geometry import angle_between, slerp


class TimedBuffer:
    """Time-ordered samples with interpolation. Out-of-order samples are dropped."""

    def __init__(self, interp, max_age_us=2_000_000, max_gap_us=100_000, max_extrap_us=20_000):
        self._interp = interp
        self.max_age_us = max_age_us
        self.max_gap_us = max_gap_us        # refuse to interpolate across a dropout
        self.max_extrap_us = max_extrap_us  # allow holding the edge sample this long
        self._t = deque()
        self._v = deque()

    def __len__(self):
        return len(self._t)

    def add(self, t_us, value):
        t_us = int(t_us)
        if self._t and t_us <= self._t[-1]:
            return
        self._t.append(t_us)
        self._v.append(np.asarray(value, float))
        while self._t[-1] - self._t[0] > self.max_age_us:
            self._t.popleft()
            self._v.popleft()

    def latest(self):
        return (self._t[-1], self._v[-1]) if self._t else None

    def at(self, t_us):
        """Value at t_us, or None if t_us is outside the buffer or inside a gap."""
        if not self._t:
            return None
        t = list(self._t)
        i = bisect.bisect_left(t, t_us)
        if i == 0:
            return self._v[0] if t[0] - t_us <= self.max_extrap_us else None
        if i == len(t):
            return self._v[-1] if t_us - t[-1] <= self.max_extrap_us else None
        t0, t1 = t[i - 1], t[i]
        if t1 - t0 > self.max_gap_us:
            return None
        return self._interp(self._v[i - 1], self._v[i], (t_us - t0) / (t1 - t0))


class PoseHistory:
    def __init__(self, **buffer_kwargs):
        self.attitude = TimedBuffer(slerp, **buffer_kwargs)
        self.position = TimedBuffer(lambda a, b, s: a + s * (b - a), **buffer_kwargs)

    def at(self, t_us):
        """(q [w,x,y,z], p_n [N,E,D]) at t_us, or None."""
        q = self.attitude.at(t_us)
        p = self.position.at(t_us)
        if q is None or p is None:
            return None
        return q, p

    def angular_rate(self, t_us, window_us=20_000):
        """Mean angular rate (rad/s) over [t - window/2, t + window/2], or None."""
        q0 = self.attitude.at(t_us - window_us // 2)
        q1 = self.attitude.at(t_us + window_us // 2)
        if q0 is None or q1 is None:
            return None
        return angle_between(q0, q1) / (window_us * 1e-6)

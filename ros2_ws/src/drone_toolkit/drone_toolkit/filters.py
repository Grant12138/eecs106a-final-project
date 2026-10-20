"""Scalar/vector signal helpers that are handy in control loops."""
from collections import deque
import numpy as np


class LowPass:
    """First-order IIR: y += alpha * (x - y). alpha from time constant if dt given."""
    def __init__(self, alpha: float = 0.2, tau: float = None):
        self.alpha, self.tau, self.y = alpha, tau, None

    def update(self, x, dt: float = None):
        x = np.asarray(x, float)
        if self.y is None:
            self.y = x.copy(); return self.y
        a = self.alpha if (self.tau is None or dt is None) else min(1.0, dt / (self.tau + dt))
        self.y = self.y + a * (x - self.y)
        return self.y

    def reset(self): self.y = None


class RateLimiter:
    """Limits |dy/dt| per component. Useful to smooth velocity commands."""
    def __init__(self, max_rate):
        self.max_rate = np.asarray(max_rate, float); self.y = None

    def update(self, x, dt: float):
        x = np.asarray(x, float)
        if self.y is None or dt <= 0:
            self.y = x.copy(); return self.y
        step = np.clip(x - self.y, -self.max_rate * dt, self.max_rate * dt)
        self.y = self.y + step
        return self.y

    def reset(self): self.y = None


class MovingAverage:
    def __init__(self, n: int):
        self.buf = deque(maxlen=n)

    def update(self, x):
        self.buf.append(np.asarray(x, float)); return np.mean(self.buf, axis=0)

    def reset(self): self.buf.clear()


class Debouncer:
    """Condition must hold for `hold_time` seconds before `ok` becomes True."""
    def __init__(self, hold_time: float):
        self.hold_time, self.t_start = hold_time, None

    def update(self, cond: bool, t: float) -> bool:
        if not cond:
            self.t_start = None; return False
        self.t_start = t if self.t_start is None else self.t_start
        return t - self.t_start >= self.hold_time

    def reset(self): self.t_start = None


class Watchdog:
    """True if no `kick()` for longer than `timeout`."""
    def __init__(self, timeout: float):
        self.timeout, self.t_last = timeout, None

    def kick(self, t: float): self.t_last = t
    def expired(self, t: float) -> bool: return self.t_last is None or t - self.t_last > self.timeout
    def age(self, t: float) -> float: return float('inf') if self.t_last is None else t - self.t_last

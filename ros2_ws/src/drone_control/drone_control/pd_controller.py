"""PD visual servoing with optional velocity feed-forward. Pure numpy."""
from dataclasses import dataclass, field
import numpy as np


@dataclass
class PDGains:
    kp: np.ndarray = field(default_factory=lambda: np.array([0.8, 0.8, 0.6]))
    kd: np.ndarray = field(default_factory=lambda: np.array([0.3, 0.3, 0.2]))
    kff: float = 1.0                 # feed-forward gain on target velocity (0 = off)
    v_max: np.ndarray = field(default_factory=lambda: np.array([0.5, 0.5, 0.4]))  # m/s
    kp_yaw: float = 1.0
    yaw_rate_max: float = 1.0        # rad/s


class PDController:
    """Drives the drone so that (drone_pos + offset) -> target_pos.
    `offset` is the desired drone position relative to the target at release
    (e.g. [0, 0, h] to hover h metres above it)."""

    def __init__(self, gains: PDGains = PDGains()):
        self.g = gains
        self._prev_err = None
        self._prev_t = None

    def reset(self):
        self._prev_err = None
        self._prev_t = None

    def compute(self, drone_pos, target_pos, t: float, target_vel=None,
                offset=(0.0, 0.0, 1.0), lead_time: float = 0.0,
                drone_yaw: float = 0.0, desired_yaw: float = None):
        drone_pos = np.asarray(drone_pos, float)
        target_pos = np.asarray(target_pos, float)
        target_vel = np.zeros(3) if target_vel is None else np.asarray(target_vel, float)
        setpoint = target_pos + target_vel * lead_time + np.asarray(offset, float)
        err = setpoint - drone_pos
        d_err = np.zeros(3)
        if self._prev_err is not None and t > self._prev_t:
            d_err = (err - self._prev_err) / (t - self._prev_t)
        self._prev_err, self._prev_t = err, t
        v = self.g.kp * err + self.g.kd * d_err + self.g.kff * target_vel
        v = np.clip(v, -self.g.v_max, self.g.v_max)
        yaw_rate = 0.0
        if desired_yaw is not None:
            yaw_err = (desired_yaw - drone_yaw + np.pi) % (2 * np.pi) - np.pi
            yaw_rate = float(np.clip(self.g.kp_yaw * yaw_err, -self.g.yaw_rate_max, self.g.yaw_rate_max))
        return v, yaw_rate, err

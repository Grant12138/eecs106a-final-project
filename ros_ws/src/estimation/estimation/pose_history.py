"""Recent drone attitude and position, looked up at any recent time."""

from bisect import bisect_left
import math
from typing import List, Optional

import numpy as np


def slerp(q0, q1, fraction: float) -> np.ndarray:
    """Interpolate between two unit quaternions (w, x, y, z)."""
    q0 = np.asarray(q0, dtype=float)
    q1 = np.asarray(q1, dtype=float)
    dot = float(np.dot(q0, q1))
    if dot < 0.0:
        # q and -q are the same rotation; flip one to take the short way
        q1 = -q1
        dot = -dot
    if dot > 0.9995:
        # Nearly identical: linear interpolation is accurate and avoids 0 / 0
        q = q0 + fraction * (q1 - q0)
        return q / np.linalg.norm(q)
    theta = math.acos(dot)
    return (math.sin((1.0 - fraction) * theta) * q0
            + math.sin(fraction * theta) * q1) / math.sin(theta)


def angle_between(q0, q1) -> float:
    """Rotation angle (rad) that takes attitude q0 to attitude q1."""
    q0 = np.asarray(q0, dtype=float) / np.linalg.norm(q0)
    q1 = np.asarray(q1, dtype=float) / np.linalg.norm(q1)
    return 2.0 * math.acos(min(1.0, abs(float(np.dot(q0, q1)))))


class _TimeSeries:
    """Samples in time order, keeping the last max_age seconds."""

    def __init__(self, max_age: float):
        self._max_age = max_age
        self._times: List[float] = []
        self._values: List[np.ndarray] = []

    def add(self, time: float, value) -> None:
        if self._times and time <= self._times[-1]:
            return  # Out of order or repeated
        self._times.append(time)
        self._values.append(np.asarray(value, dtype=float))
        cutoff = bisect_left(self._times, time - self._max_age)
        if cutoff > 0:
            del self._times[:cutoff]
            del self._values[:cutoff]

    def span(self):
        return (self._times[0], self._times[-1]) if self._times else None

    def shift(self, delta) -> None:
        self._values = [value + delta for value in self._values]

    def clear(self) -> None:
        self._times.clear()
        self._values.clear()

    def bracket(self, time: float, max_extrapolation: float):
        """
        Return (before, after, fraction) for interpolating at time.

        Returns None if time is older than the oldest sample, or newer than
        the newest one by more than max_extrapolation (then the newest sample
        is held).
        """
        if not self._times or time < self._times[0]:
            return None
        if time >= self._times[-1]:
            if time - self._times[-1] > max_extrapolation:
                return None
            return self._values[-1], self._values[-1], 0.0
        i = bisect_left(self._times, time)
        if self._times[i] == time:
            return self._values[i], self._values[i], 0.0
        t0, t1 = self._times[i - 1], self._times[i]
        return self._values[i - 1], self._values[i], (time - t0) / (t1 - t0)


class PoseHistory:
    """
    Attitude and position history, interpolated to a detection's time.

    All times are in seconds, on one clock (ROS time after converting PX4's
    timestamps, see clock_offset.ClockOffset).
    """

    def __init__(self, max_age: float = 2.0, max_extrapolation: float = 0.02):
        self._attitudes = _TimeSeries(max_age)
        self._positions = _TimeSeries(max_age)
        self._max_extrapolation = max_extrapolation

    def add_attitude(self, time: float, q) -> None:
        """Add a Hamilton quaternion (w, x, y, z), body to NED."""
        self._attitudes.add(time, np.asarray(q, dtype=float) / np.linalg.norm(q))

    def add_position(self, time: float, position) -> None:
        """Add a reference point position (north, east, down)."""
        self._positions.add(time, position)

    def shift_positions(self, delta) -> None:
        """
        Move stored positions by a PX4 position reset (delta_xy, delta_z).

        PX4 reports positions after a reset offset by delta, so moving the
        older samples keeps the whole history in one frame.
        """
        self._positions.shift(np.asarray(delta, dtype=float))

    def clear_attitudes(self) -> None:
        """Forget attitudes after a PX4 heading reset (can't interpolate across it)."""
        self._attitudes.clear()

    def attitude_at(self, time: float) -> Optional[np.ndarray]:
        found = self._attitudes.bracket(time, self._max_extrapolation)
        if found is None:
            return None
        q0, q1, fraction = found
        return slerp(q0, q1, fraction)

    def position_at(self, time: float) -> Optional[np.ndarray]:
        found = self._positions.bracket(time, self._max_extrapolation)
        if found is None:
            return None
        p0, p1, fraction = found
        return p0 + fraction * (p1 - p0)

    def angular_rate_at(self, time: float, half_window: float = 0.05) -> Optional[float]:
        """
        Average rotation rate (rad/s) over time +- half_window.

        PX4 doesn't bridge its angular velocity topic by default, so this is
        worked out from the attitude history. The window is clipped to the
        history, which matters for the newest detections.
        """
        span = self._attitudes.span()
        if span is None:
            return None
        start = max(time - half_window, span[0])
        end = min(time + half_window, span[1])
        if end - start < 1e-3:
            return None
        q_start = self.attitude_at(start)
        q_end = self.attitude_at(end)
        if q_start is None or q_end is None:
            return None
        return angle_between(q_start, q_end) / (end - start)

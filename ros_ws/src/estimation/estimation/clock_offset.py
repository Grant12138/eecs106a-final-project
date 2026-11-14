"""Convert PX4 timestamps to ROS time."""

from collections import deque
from typing import Optional


class ClockOffset:
    """
    Estimate ros_time - px4_time from when PX4 messages arrive.

    PX4 stamps its messages with its own clock (microseconds since boot),
    while camera images are stamped in ROS time. A message stamped px4_time
    arrives at receive_time = px4_time + offset + delay, where the delay is
    never negative. So the smallest receive_time - px4_time seen recently is
    the offset plus the shortest delay, which over the serial link should be
    around a millisecond.

    This works whether or not PX4's timestamps were already synced to the
    companion computer: the offset just comes out near zero. Only recent
    samples count, so the estimate follows the two clocks drifting apart.
    """

    def __init__(self, window: float = 10.0):
        self._window = window
        # (receive_time, difference) pairs whose differences increase from
        # front to back, so the front holds the smallest in the window.
        self._candidates = deque()

    def add(self, px4_time: float, receive_time: float) -> None:
        """Add one message: its PX4 stamp and the ROS time it arrived (s)."""
        difference = receive_time - px4_time
        # An older, larger difference can never be the minimum again
        while self._candidates and self._candidates[-1][1] >= difference:
            self._candidates.pop()
        self._candidates.append((receive_time, difference))
        while receive_time - self._candidates[0][0] > self._window:
            self._candidates.popleft()

    @property
    def offset(self) -> Optional[float]:
        """Return the estimate of ros_time - px4_time (s), or None before any data."""
        return self._candidates[0][1] if self._candidates else None

    def to_ros(self, px4_time: float) -> Optional[float]:
        offset = self.offset
        return None if offset is None else px4_time + offset

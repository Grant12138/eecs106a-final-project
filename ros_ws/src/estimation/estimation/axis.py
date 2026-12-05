"""Which way the pickup box points: a direction either way along its long side."""

from collections import deque
import math
from typing import Optional


def wrap_half_turn(angle: float) -> float:
    """Wrap an angle to [-pi/2, pi/2): directions along a line, either way along it."""
    return (angle + math.pi / 2) % math.pi - math.pi / 2


class AxisTracker:
    """
    Average the box's direction over its latest sightings.

    A box looks the same turned half a turn, so 10 and 190 degrees are the same
    direction, and a plain average of the two (100) would be wrong. Averaging doubled
    angles handles it: both double to 20 (380 is 20), which halves back to 10.
    """

    def __init__(self, max_sightings: int = 15, min_sightings: int = 3):
        self._min_sightings = min_sightings
        self._samples = deque(maxlen=max_sightings)  # (cos 2a, sin 2a)

    def add(self, yaw: float) -> None:
        """Add one sighting's direction (rad, heading from north toward east)."""
        self._samples.append((math.cos(2.0 * yaw), math.sin(2.0 * yaw)))

    @property
    def yaw(self) -> Optional[float]:
        """Return the average direction in [-pi/2, pi/2), or None before enough sightings."""
        if len(self._samples) < self._min_sightings:
            return None
        cos_sum = sum(c for c, _ in self._samples)
        sin_sum = sum(s for _, s in self._samples)
        return wrap_half_turn(math.atan2(sin_sum, cos_sum) / 2.0)

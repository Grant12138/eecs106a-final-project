"""Record where the ground is while the drone sits on it."""

from collections import deque
import statistics
from typing import Optional


class GroundTracker:
    """
    Track the ground's Down coordinate (D_ground) in PX4's local NED frame.

    While PX4 reports the drone as landed, the ground is the reference
    point's Down coordinate plus the reference point's height above the
    ground. The result is the median over the last few seconds on the ground,
    skipping the newest samples, since a takeoff starts a moment before PX4
    stops reporting landed. In the air the last value is kept.
    """

    def __init__(self, reference_height: float, window: float = 3.0, skip_latest: float = 0.5):
        # Height of the reference point above the ground when landed (m)
        self.reference_height = reference_height
        self._window = window
        self._skip_latest = skip_latest
        self._samples = deque()  # (time, down)
        self._ground_down: Optional[float] = None
        self._landed = False

    @property
    def ground_down(self) -> Optional[float]:
        """Return D_ground (m), or None until the drone has been seen landed."""
        return self._ground_down

    @property
    def landed(self) -> bool:
        return self._landed

    def set_landed(self, landed: bool) -> None:
        if landed and not self._landed:
            # Touched down, possibly somewhere new: start a fresh record
            self._samples.clear()
        self._landed = landed

    def add_position(self, time: float, down: float) -> None:
        """Add the reference point's Down coordinate (m) at time (s)."""
        if not self._landed:
            return
        self._samples.append((time, down))
        while time - self._samples[0][0] > self._window:
            self._samples.popleft()
        settled = [d for t, d in self._samples if t <= time - self._skip_latest]
        if settled:
            self._ground_down = statistics.median(settled) + self.reference_height

    def shift(self, delta_down: float) -> None:
        """Follow a jump in PX4's height estimate (VehicleLocalPosition.delta_z)."""
        if self._ground_down is not None:
            self._ground_down += delta_down
        self._samples = deque((t, d + delta_down) for t, d in self._samples)

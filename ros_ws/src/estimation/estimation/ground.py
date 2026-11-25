"""Where the ground is: recorded on the pad, then measured from the target's center dot."""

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


class DotGround:
    """
    Track the ground's Down coordinate at the target, measured from the center dot.

    PX4's height drifts during a flight, and the ground at the target can be
    higher or lower than at the pad. Near the target the dot's apparent size
    gives the real height, so this is used instead of GroundTracker's. The
    result is the median of the last few sightings.
    """

    def __init__(self, window: int = 15, min_sightings: int = 5):
        self._min_sightings = min_sightings
        self._samples = deque(maxlen=window)

    @property
    def ground_down(self) -> Optional[float]:
        """Return D_ground at the target (m), or None until the dot has been seen enough."""
        if len(self._samples) < self._min_sightings:
            return None
        return statistics.median(self._samples)

    def add(self, down: float) -> None:
        """Add the dot's Down coordinate from one sighting (m)."""
        self._samples.append(down)

    def shift(self, delta_down: float) -> None:
        """Follow a jump in PX4's height estimate (VehicleLocalPosition.delta_z)."""
        self._samples = deque((d + delta_down for d in self._samples), self._samples.maxlen)

    def reset(self) -> None:
        self._samples.clear()

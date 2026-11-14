"""Combine ground sightings of the target into one position estimate."""

import math
from typing import Optional

import numpy as np


class TargetFilter:
    """
    Weighted average of target sightings in north and east.

    Each sighting is weighted by 1 / sigma^2, where sigma grows with height
    (see geometry.ground_sigma), so low sightings count much more than high
    ones. Written as a Kalman filter for a target that doesn't move. North
    and east get the same variance, so the state is a 2D mean and a single
    variance. A small process noise makes old sightings slowly count less,
    so the estimate can follow slow drift in PX4's local position. With zero
    process noise this is exactly the weighted average.

    Sightings more than gate_sigma standard deviations from the estimate are
    rejected. After max_rejections rejections in a row, the estimate is
    assumed wrong (for example, it started from a false detection), and the
    filter restarts from the latest sighting.
    """

    def __init__(
        self,
        process_noise: float = 0.01,
        gate_sigma: float = 3.0,
        min_detections: int = 5,
        max_rejections: int = 10,
    ):
        # Variance added per second (m^2/s), per axis
        self.process_noise = process_noise
        self.gate_sigma = gate_sigma
        self.min_detections = min_detections
        self.max_rejections = max_rejections
        self.reset()

    def reset(self) -> None:
        self._mean: Optional[np.ndarray] = None
        self._variance = math.inf
        self._time = 0.0
        self._accepted = 0
        self._rejected_in_a_row = 0

    @property
    def has_estimate(self) -> bool:
        return self._mean is not None

    @property
    def valid(self) -> bool:
        return self._accepted >= self.min_detections

    @property
    def north(self) -> float:
        return float(self._mean[0]) if self._mean is not None else math.nan

    @property
    def east(self) -> float:
        return float(self._mean[1]) if self._mean is not None else math.nan

    @property
    def std_dev(self) -> float:
        """1-sigma uncertainty per axis (m), as of the last sighting."""
        return math.sqrt(self._variance)

    @property
    def num_detections(self) -> int:
        """Sightings accepted since the filter last (re)started."""
        return self._accepted

    def update(self, time: float, north: float, east: float, sigma: float) -> bool:
        """Add a sighting with 1-sigma error sigma (m). Returns True if accepted."""
        measurement = np.array([north, east], dtype=float)
        measurement_variance = sigma * sigma
        if self._mean is None:
            self._restart(time, measurement, measurement_variance)
            return True

        # The estimate gets less certain as time passes
        if time > self._time:
            self._variance += self.process_noise * (time - self._time)
            self._time = time

        innovation = measurement - self._mean
        total_variance = self._variance + measurement_variance
        if float(innovation @ innovation) > self.gate_sigma ** 2 * total_variance:
            self._rejected_in_a_row += 1
            if self._rejected_in_a_row >= self.max_rejections:
                self._restart(time, measurement, measurement_variance)
                return True
            return False

        gain = self._variance / total_variance
        self._mean = self._mean + gain * innovation
        self._variance = (1.0 - gain) * self._variance
        self._accepted += 1
        self._rejected_in_a_row = 0
        return True

    def shift(self, delta_north: float, delta_east: float) -> None:
        """
        Move the estimate with a jump in PX4's local position.

        When PX4's EKF resets its position, everything it reports afterwards
        is offset by VehicleLocalPosition.delta_xy, so the target estimate has
        to move by the same amount to stay in the same place.
        """
        if self._mean is not None:
            self._mean = self._mean + np.array([delta_north, delta_east])

    def _restart(self, time: float, measurement: np.ndarray, variance: float) -> None:
        self._mean = measurement
        self._variance = variance
        self._time = time
        self._accepted = 1
        self._rejected_in_a_row = 0

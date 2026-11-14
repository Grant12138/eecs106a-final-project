import math

from estimation.target_filter import TargetFilter
import numpy as np
import pytest


def test_empty_filter():
    target = TargetFilter()
    assert not target.has_estimate
    assert not target.valid
    assert math.isnan(target.north)


def test_converges_on_noisy_sightings():
    rng = np.random.default_rng(2)
    target = TargetFilter(process_noise=0.0)
    for i in range(200):
        sigma = 0.3
        target.update(i / 30, 5.0 + rng.normal(0, sigma), -3.0 + rng.normal(0, sigma), sigma)
    assert target.north == pytest.approx(5.0, abs=0.1)
    assert target.east == pytest.approx(-3.0, abs=0.1)
    # 200 sightings of sigma 0.3 average to sigma 0.3 / sqrt(200)
    assert target.std_dev == pytest.approx(0.3 / math.sqrt(200), rel=1e-6)


def test_valid_after_min_detections():
    target = TargetFilter(min_detections=3)
    target.update(0.0, 1.0, 1.0, 0.2)
    target.update(0.1, 1.0, 1.0, 0.2)
    assert not target.valid
    target.update(0.2, 1.0, 1.0, 0.2)
    assert target.valid


def test_low_sightings_count_more_than_high_ones():
    target = TargetFilter(process_noise=0.0)
    target.update(0.0, 0.0, 0.0, sigma=0.3)  # From 15 m
    target.update(0.1, 0.5, 0.0, sigma=0.03)  # From 1.5 m
    # Weights 1/0.09 and 1/0.0009: the low sighting gets 100/101 of the say
    assert target.north == pytest.approx(0.5 * 100 / 101)


def test_outlier_is_rejected():
    target = TargetFilter()
    for i in range(10):
        target.update(i * 0.1, 2.0, 2.0, 0.1)
    assert not target.update(1.0, 12.0, 2.0, 0.1)
    assert target.north == pytest.approx(2.0, abs=1e-6)


def test_restarts_after_repeated_rejections():
    target = TargetFilter(max_rejections=5, min_detections=3)
    target.update(0.0, 30.0, 30.0, 0.2)  # False first detection
    for i in range(1, 5):
        assert not target.update(i * 0.1, 0.0, 0.0, 0.2)
    assert target.update(0.5, 0.0, 0.0, 0.2)  # Fifth rejection restarts here
    assert target.north == pytest.approx(0.0)
    assert target.num_detections == 1
    assert not target.valid


def test_uncertainty_grows_without_sightings():
    target = TargetFilter(process_noise=0.01)
    target.update(0.0, 0.0, 0.0, 0.1)
    # A sighting 10 s later 0.5 m away: variance grew from 0.01 to 0.11, so
    # the estimate moves 0.11 / 0.12 of the way
    target.update(10.0, 0.5, 0.0, 0.1)
    assert target.north == pytest.approx(0.5 * 0.11 / 0.12)


def test_shift_follows_a_position_reset():
    target = TargetFilter()
    target.update(0.0, 4.0, 5.0, 0.1)
    target.shift(1.5, -0.5)
    assert target.north == pytest.approx(5.5)
    assert target.east == pytest.approx(4.5)

import math

from estimation.axis import AxisTracker, wrap_half_turn
import pytest


def deg(value):
    return math.radians(value)


@pytest.mark.parametrize('angle, wrapped', [
    (0, 0), (10, 10), (190, 10), (-170, 10), (89, 89), (91, -89), (-90, -90), (270, -90),
])
def test_wrap_half_turn(angle, wrapped):
    assert wrap_half_turn(deg(angle)) == pytest.approx(deg(wrapped))


def test_a_box_turned_half_a_turn_points_the_same_way():
    tracker = AxisTracker()
    for yaw in [10, 190, 10, 190]:
        tracker.add(deg(yaw))
    assert tracker.yaw == pytest.approx(deg(10))


def test_average_across_the_wrap():
    tracker = AxisTracker()
    for yaw in [88, -88, 86, -86]:
        tracker.add(deg(yaw))
    # All within a few degrees of straight east-west: -90 (the same as 90)
    assert abs(wrap_half_turn(tracker.yaw - deg(90))) < deg(0.01)


def test_needs_a_few_sightings():
    tracker = AxisTracker(min_sightings=3)
    tracker.add(deg(30))
    tracker.add(deg(30))
    assert tracker.yaw is None
    tracker.add(deg(30))
    assert tracker.yaw == pytest.approx(deg(30))


def test_old_sightings_drop_out():
    tracker = AxisTracker(max_sightings=5)
    for _ in range(5):
        tracker.add(deg(0))
    for _ in range(5):
        tracker.add(deg(40))
    assert tracker.yaw == pytest.approx(deg(40))

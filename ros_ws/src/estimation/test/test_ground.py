from estimation.ground import DotGround, GroundTracker
import pytest


def sit_on_pad(tracker, start, end, down, rate=50):
    for i in range(int((end - start) * rate)):
        tracker.add_position(start + i / rate, down)


def test_unknown_until_landed():
    tracker = GroundTracker(reference_height=0.2)
    tracker.add_position(0.0, 0.05)
    assert tracker.ground_down is None


def test_ground_is_position_plus_reference_height():
    tracker = GroundTracker(reference_height=0.2)
    tracker.set_landed(True)
    sit_on_pad(tracker, 0.0, 3.0, 0.05)
    assert tracker.ground_down == pytest.approx(0.25)


def test_takeoff_freezes_ground_before_the_climb():
    tracker = GroundTracker(reference_height=0.2, skip_latest=0.5)
    tracker.set_landed(True)
    sit_on_pad(tracker, 0.0, 3.0, 0.05)
    # Climbing for 0.4 s before PX4 stops reporting landed
    for i in range(20):
        tracker.add_position(3.0 + i * 0.02, 0.05 - 0.5 * i * 0.02)
    tracker.set_landed(False)
    tracker.add_position(3.5, -5.0)
    assert tracker.ground_down == pytest.approx(0.25)


def test_noise_on_the_pad_is_rejected_by_the_median():
    tracker = GroundTracker(reference_height=0.0)
    tracker.set_landed(True)
    for i in range(150):
        tracker.add_position(i / 50, 0.10 if i % 10 else 3.0)  # Occasional spike
    assert tracker.ground_down == pytest.approx(0.10)


def test_landing_again_starts_a_new_record():
    tracker = GroundTracker(reference_height=0.0)
    tracker.set_landed(True)
    sit_on_pad(tracker, 0.0, 3.0, 0.0)
    tracker.set_landed(False)
    tracker.set_landed(True)
    sit_on_pad(tracker, 60.0, 63.0, 1.0)  # Landed somewhere 1 m lower
    assert tracker.ground_down == pytest.approx(1.0)


def test_shift_follows_a_height_reset():
    tracker = GroundTracker(reference_height=0.2)
    tracker.set_landed(True)
    sit_on_pad(tracker, 0.0, 3.0, 0.0)
    tracker.shift(-0.3)
    assert tracker.ground_down == pytest.approx(-0.1)


def test_dot_ground_needs_several_sightings():
    ground = DotGround(min_sightings=5)
    for _ in range(4):
        ground.add(1.0)
    assert ground.ground_down is None
    ground.add(1.0)
    assert ground.ground_down == pytest.approx(1.0)


def test_dot_ground_uses_recent_sightings_and_rejects_a_bad_one():
    ground = DotGround(window=15)
    for _ in range(30):
        ground.add(1.0)
    for i in range(15):
        ground.add(9.0 if i == 7 else 1.3)
    assert ground.ground_down == pytest.approx(1.3)


def test_dot_ground_follows_a_height_reset_and_can_start_over():
    ground = DotGround(window=15, min_sightings=5)
    for _ in range(20):
        ground.add(1.0)
    ground.shift(-0.4)
    assert ground.ground_down == pytest.approx(0.6)
    for _ in range(20):
        ground.add(0.5)  # Still limited to the window after a shift
    assert ground.ground_down == pytest.approx(0.5)
    ground.reset()
    assert ground.ground_down is None

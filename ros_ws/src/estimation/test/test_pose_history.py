import math

from estimation.pose_history import angle_between, PoseHistory, slerp
import numpy as np
import pytest


def yaw_quaternion(yaw):
    return np.array([math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)])


def test_position_is_interpolated():
    history = PoseHistory()
    history.add_position(1.0, [0.0, 0.0, -10.0])
    history.add_position(1.1, [1.0, 2.0, -12.0])
    assert np.allclose(history.position_at(1.025), [0.25, 0.5, -10.5])


def test_attitude_is_interpolated_along_the_rotation():
    history = PoseHistory()
    history.add_attitude(1.0, yaw_quaternion(0.0))
    history.add_attitude(1.1, yaw_quaternion(math.radians(90)))
    q = history.attitude_at(1.05)
    assert angle_between(q, yaw_quaternion(math.radians(45))) == pytest.approx(0.0, abs=1e-6)


def test_slerp_takes_the_short_way_when_signs_differ():
    q = slerp(yaw_quaternion(0.0), -yaw_quaternion(math.radians(20)), 0.5)
    assert angle_between(q, yaw_quaternion(math.radians(10))) == pytest.approx(0.0, abs=1e-6)


def test_times_outside_the_history_are_refused():
    history = PoseHistory(max_extrapolation=0.02)
    history.add_position(1.0, [0.0, 0.0, 0.0])
    history.add_position(1.1, [1.0, 0.0, 0.0])
    assert history.position_at(0.99) is None
    # Slightly newer than the newest sample: hold it
    assert np.allclose(history.position_at(1.11), [1.0, 0.0, 0.0])
    assert history.position_at(1.15) is None


def test_old_samples_are_dropped():
    history = PoseHistory(max_age=1.0)
    for i in range(30):
        history.add_position(i * 0.1, [float(i), 0.0, 0.0])
    assert history.position_at(1.0) is None
    assert history.position_at(2.0) is not None


def test_out_of_order_samples_are_ignored():
    history = PoseHistory()
    history.add_position(1.0, [0.0, 0.0, 0.0])
    history.add_position(1.2, [2.0, 0.0, 0.0])
    history.add_position(1.1, [99.0, 0.0, 0.0])
    assert np.allclose(history.position_at(1.1), [1.0, 0.0, 0.0])


def test_position_reset_shifts_the_history():
    history = PoseHistory()
    history.add_position(1.0, [0.0, 0.0, -10.0])
    history.shift_positions([2.0, -1.0, 0.5])
    history.add_position(1.1, [3.0, -1.0, -9.5])
    assert np.allclose(history.position_at(1.05), [2.5, -1.0, -9.5])


def test_heading_reset_clears_attitudes():
    history = PoseHistory()
    history.add_attitude(1.0, yaw_quaternion(0.0))
    history.clear_attitudes()
    assert history.attitude_at(1.0) is None


def test_angular_rate_from_attitudes():
    history = PoseHistory()
    for i in range(101):
        t = i * 0.01
        history.add_attitude(t, yaw_quaternion(0.5 * t))  # 0.5 rad/s
    assert history.angular_rate_at(0.5) == pytest.approx(0.5, rel=1e-3)
    # Near the newest sample the window is clipped but the rate holds
    assert history.angular_rate_at(1.0) == pytest.approx(0.5, rel=1e-3)
    assert PoseHistory().angular_rate_at(0.5) is None

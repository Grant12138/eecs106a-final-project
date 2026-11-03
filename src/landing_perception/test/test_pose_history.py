import math

import numpy as np

from landing_perception.geometry import angle_between, euler_to_rot, rot_to_quat
from landing_perception.pose_history import PoseHistory, TimedBuffer


def lerp_buffer(**kw):
    return TimedBuffer(lambda a, b, s: a + s * (b - a), **kw)


def test_interpolates_between_samples():
    b = lerp_buffer()
    b.add(1_000_000, [0.0])
    b.add(1_010_000, [10.0])
    np.testing.assert_allclose(b.at(1_002_500), [2.5])


def test_edges_and_gaps():
    b = lerp_buffer(max_gap_us=50_000, max_extrap_us=20_000)
    b.add(0, [0.0])
    b.add(10_000, [1.0])
    b.add(200_000, [2.0])                # 190 ms gap
    assert b.at(-10_000) is not None     # within extrapolation
    assert b.at(-30_000) is None
    assert b.at(100_000) is None         # inside the gap
    np.testing.assert_allclose(b.at(215_000), [2.0])
    assert b.at(230_000) is None


def test_drops_old_and_out_of_order():
    b = lerp_buffer(max_age_us=100_000)
    for t in range(0, 300_000, 10_000):
        b.add(t, [t])
    b.add(5_000, [-1])  # out of order
    assert b.latest()[0] == 290_000
    assert len(b) == 11


def test_attitude_slerp_and_rate():
    h = PoseHistory()
    rate = math.radians(90)  # 90 deg/s yaw
    for i in range(50):
        t = i * 4_000
        h.attitude.add(t, rot_to_quat(euler_to_rot(0, 0, rate * t * 1e-6)))
        h.position.add(t, [0, 0, -5 - t * 1e-6])
    q, p = h.at(102_000)
    expected = rot_to_quat(euler_to_rot(0, 0, rate * 0.102))
    assert angle_between(q, expected) < 1e-6
    np.testing.assert_allclose(p, [0, 0, -5.102])
    assert abs(h.angular_rate(100_000) - rate) < 1e-3

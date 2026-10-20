import numpy as np
from drone_estimation.kalman import TargetKF


def test_converges_to_constant_velocity():
    kf = TargetKF(accel_std=0.1)
    R = np.eye(3) * 0.02**2
    rng = np.random.default_rng(0)
    v = np.array([0.3, -0.1, 0.0])
    for i in range(200):
        t = i * 0.05
        kf.predict(0.05)
        kf.update(v * t + rng.normal(0, 0.02, 3), R, t)
    assert np.allclose(kf.velocity, v, atol=0.05)
    assert np.allclose(kf.position, v * 199 * 0.05, atol=0.05)


def test_covariance_grows_without_measurements():
    kf = TargetKF()
    kf.update(np.zeros(3), np.eye(3) * 1e-4, 0.0)
    s0 = kf.position_std_xy
    for _ in range(40):
        kf.predict(0.05)
    assert kf.position_std_xy > s0

import numpy as np

from landing_perception.target_filter import FilterParams, TargetFilter

TRUE = np.array([5.0, -3.0])


def feed(f, n, sigma=0.3, t0=0, dt_us=33_000, offset=(0, 0), seed=0):
    rng = np.random.default_rng(seed)
    for i in range(n):
        f.update(TRUE + offset + rng.normal(0, sigma, 2), sigma, t0 + i * dt_us)
    return t0 + n * dt_us


def test_converges_and_becomes_valid():
    f = TargetFilter()
    assert not f.valid
    feed(f, 4)
    assert not f.valid
    feed(f, 100, t0=200_000)
    assert f.valid
    assert np.linalg.norm(f.x - TRUE) < 0.1
    assert f.std < 0.1


def test_weighted_mean_without_process_noise():
    f = TargetFilter(FilterParams(process_noise=0.0, gate_sigma=1e9))
    f.update([0, 0], 1.0, 0)
    f.update([3, 0], 0.5, 1)   # 4x the weight
    np.testing.assert_allclose(f.x, [2.4, 0])
    np.testing.assert_allclose(f.var, 1 / (1 + 4))


def test_rejects_outlier():
    f = TargetFilter()
    t = feed(f, 20)
    x = f.x.copy()
    assert not f.update(TRUE + [8, 0], 0.3, t)
    np.testing.assert_allclose(f.x, x)
    assert f.n_rejected == 1 and f.valid


def test_resets_after_consecutive_rejections():
    """A bad first detection must not lock out the real target forever."""
    f = TargetFilter(FilterParams(reset_after=5, n_valid=5))
    f.update(TRUE + [10, 10], 0.3, 0)  # false positive first
    t = feed(f, 30, t0=33_000)
    assert f.valid
    assert np.linalg.norm(f.x - TRUE) < 0.2


def test_process_noise_follows_drift():
    """With EKF drift the estimate should follow; the gate must not lock it out."""
    f = TargetFilter(FilterParams(process_noise=0.05))
    t = feed(f, 60, sigma=0.1)
    feed(f, 300, sigma=0.1, t0=t, offset=(0.5, 0))  # 50 cm shift over 10 s
    assert np.linalg.norm(f.x - (TRUE + [0.5, 0])) < 0.15

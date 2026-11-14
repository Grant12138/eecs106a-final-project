from estimation.clock_offset import ClockOffset
import numpy as np
import pytest


def test_no_estimate_before_data():
    clock = ClockOffset()
    assert clock.offset is None
    assert clock.to_ros(5.0) is None


def test_finds_offset_through_random_delays():
    rng = np.random.default_rng(1)
    clock = ClockOffset(window=10.0)
    true_offset = 1_790_000_000.0
    for i in range(2000):
        px4_time = 100.0 + i * 0.005
        # Every message is delayed by 1 to 30 ms
        clock.add(px4_time, px4_time + true_offset + rng.uniform(0.001, 0.030))
    assert clock.offset == pytest.approx(true_offset + 0.001, abs=0.001)
    assert clock.to_ros(105.0) == pytest.approx(105.0 + true_offset, abs=0.002)


def test_follows_drift_between_clocks():
    clock = ClockOffset(window=10.0)
    for i in range(12000):
        px4_time = i * 0.005
        # Clocks drift apart at 50 ppm, a typical crystal error
        offset = 1000.0 + 50e-6 * px4_time
        clock.add(px4_time, px4_time + offset + 0.001)
    final_offset = 1000.0 + 50e-6 * 11999 * 0.005
    # The estimate lags by at most the drift across the window (0.5 ms)
    assert clock.offset == pytest.approx(final_offset + 0.001, abs=0.0006)


def test_forgets_old_samples():
    clock = ClockOffset(window=1.0)
    clock.add(0.0, 10.0)  # offset 10
    for i in range(1, 50):
        clock.add(i * 0.1, i * 0.1 + 20.0)  # offset jumps to 20
    assert clock.offset == pytest.approx(20.0)

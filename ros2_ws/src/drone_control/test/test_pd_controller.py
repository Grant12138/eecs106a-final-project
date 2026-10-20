import numpy as np
from drone_control.pd_controller import PDController, PDGains


def test_drives_toward_setpoint_and_saturates():
    pd = PDController(PDGains(v_max=np.array([0.5, 0.5, 0.4])))
    v, _, err = pd.compute([0, 0, 1], [3, 0, 0], 0.0, offset=(0, 0, 1))
    assert v[0] == 0.5 and abs(v[1]) < 1e-9 and abs(v[2]) < 1e-9
    assert np.allclose(err, [3, 0, 0])


def test_feedforward_adds_target_velocity():
    pd = PDController(PDGains(kff=1.0))
    v, _, _ = pd.compute([0, 0, 1], [0, 0, 0], 0.0, target_vel=[0.2, 0, 0], offset=(0, 0, 1))
    assert abs(v[0] - 0.2) < 1e-9

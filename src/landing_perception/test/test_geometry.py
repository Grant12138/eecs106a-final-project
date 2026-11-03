import math

import numpy as np
import pytest

from landing_perception.camera_model import CameraModel
from landing_perception.geometry import (
    R_BC_NOSE_UP, angle_between, camera_pose, euler_to_rot, ground_error_std,
    intersect_ground, quat_to_rot, rot_to_quat, slerp)

K = [520.0, 0, 640, 0, 520.0, 360, 0, 0, 1]
CAMERAS = {
    'pinhole': CameraModel(K, [0, 0, 0, 0, 0], 'plumb_bob', 1280, 720),
    'plumb_bob': CameraModel(K, [-0.25, 0.07, 0.001, -0.001, -0.008], 'plumb_bob', 1280, 720),
    'rational': CameraModel(K, [0.05, 0.0, 0.001, -0.001, 0.0, 0.3, 0.0, 0.0],
                            'rational_polynomial', 1280, 720),
    'fisheye': CameraModel(K, [0.05, -0.02, 0.003, -0.001], 'equidistant', 1280, 720),
}
D_GROUND = 0.0
TARGET = np.array([12.3, -4.5, D_GROUND])


def project(target, R_nb, p_n, cam, R_bc=R_BC_NOSE_UP, t_bc=(0.05, 0.0, 0.08)):
    """Ground truth: where the target appears in the image."""
    R_nc, c_n = camera_pose(R_nb, p_n, R_bc, t_bc)
    ray_c = R_nc.T @ (target - c_n)
    assert ray_c[2] > 0, 'target behind camera'
    return cam.ray_to_pixel(ray_c)


def estimate(uv, R_nb, p_n, cam, R_bc=R_BC_NOSE_UP, t_bc=(0.05, 0.0, 0.08)):
    R_nc, c_n = camera_pose(R_nb, p_n, R_bc, t_bc)
    return intersect_ground(cam.pixel_to_ray(*uv), R_nc, c_n, D_GROUND)


def test_quat_matches_px4_convention():
    # 90 deg yaw: body x (nose) points East
    q = [math.cos(math.pi / 4), 0, 0, math.sin(math.pi / 4)]
    np.testing.assert_allclose(quat_to_rot(q) @ [1, 0, 0], [0, 1, 0], atol=1e-12)
    # roll right wing down: body y points partly Down
    R = euler_to_rot(math.radians(10), 0, 0)
    assert (R @ [0, 1, 0])[2] > 0


@pytest.mark.parametrize('rpy', [(0, 0, 0), (0.2, -0.1, 1.0), (-0.3, 0.25, -2.5), (0, 0, math.pi)])
def test_quat_round_trip(rpy):
    R = euler_to_rot(*rpy)
    np.testing.assert_allclose(quat_to_rot(rot_to_quat(R)), R, atol=1e-12)


def test_nose_up_mount():
    # Image top (-y_cam) is the nose, image right (+x_cam) is the right wing, optical axis is down
    np.testing.assert_allclose(R_BC_NOSE_UP @ [0, -1, 0], [1, 0, 0])
    np.testing.assert_allclose(R_BC_NOSE_UP @ [1, 0, 0], [0, 1, 0])
    np.testing.assert_allclose(R_BC_NOSE_UP @ [0, 0, 1], [0, 0, 1])


def test_target_ahead_appears_at_image_top():
    cam = CAMERAS['pinhole']
    p_n = np.array([0.0, 0.0, -10.0])
    u, v = project(np.array([3.0, 0.0, 0.0]), np.eye(3), p_n, cam, t_bc=(0, 0, 0))
    assert v < 360 and abs(u - 640) < 1e-6


@pytest.mark.parametrize('name', CAMERAS)
def test_pixel_ray_round_trip(name):
    cam = CAMERAS[name]
    for u, v in [(640, 360), (100, 80), (1150, 600), (900, 200)]:
        ray = cam.pixel_to_ray(u, v)
        assert ray is not None
        np.testing.assert_allclose(cam.ray_to_pixel(ray), [u, v], atol=1e-4)


@pytest.mark.parametrize('name', CAMERAS)
def test_tilt_test_estimate_stays_put(name):
    """Simulated tilt test: any pose that sees the target recovers the same N, E."""
    cam = CAMERAS[name]
    rng = np.random.default_rng(0)
    for _ in range(200):
        h = rng.uniform(1.5, 15.0)
        p_n = np.array([TARGET[0] + rng.uniform(-0.5, 0.5) * h,
                        TARGET[1] + rng.uniform(-0.3, 0.3) * h,
                        D_GROUND - h])
        R_nb = euler_to_rot(rng.uniform(-0.35, 0.35), rng.uniform(-0.35, 0.35), rng.uniform(-math.pi, math.pi))
        R_nc, c_n = camera_pose(R_nb, p_n, R_BC_NOSE_UP, (0.05, 0.0, 0.08))
        ray_c = R_nc.T @ (TARGET - c_n)
        if ray_c[2] < 0.5 * np.linalg.norm(ray_c):  # outside a ~60 deg cone
            continue
        uv = cam.ray_to_pixel(ray_c)
        if not (0 <= uv[0] < 1280 and 0 <= uv[1] < 720):
            continue
        g = estimate(uv, R_nb, p_n, cam)
        np.testing.assert_allclose(g, TARGET, atol=1e-3)


def wrong_mount_estimates(R_wrong, poses):
    cam = CAMERAS['pinhole']
    out = []
    for rpy, p_n in poses:
        R_nb = euler_to_rot(*rpy)
        uv = project(TARGET, R_nb, np.array(p_n), cam)
        out.append(estimate(uv, R_nb, np.array(p_n), cam, R_bc=R_wrong)[:2])
    return np.array(out)


def test_turning_alone_does_not_reveal_mount_yaw_error():
    """A mount rotated about the optical axis gives a wrong but yaw-invariant estimate,
    so the tilt test must tilt and move the drone, not only turn it."""
    R_wrong = np.diag([-1.0, -1.0, 1.0]) @ R_BC_NOSE_UP  # camera mounted 180 deg off
    above = [TARGET[0] + 2.0, TARGET[1], -8.0]
    ests = wrong_mount_estimates(R_wrong, [((0, 0, yaw), above) for yaw in (0, 1.0, 2.5)])
    assert np.ptp(ests, axis=0).max() < 0.3
    assert np.linalg.norm(ests[0] - TARGET[:2]) > 3.0


@pytest.mark.parametrize('mount_error_deg', [180, 90, 5])
def test_tilting_reveals_mount_error(mount_error_deg):
    """Tilting by t at height h with a mount yaw error a shifts the estimate by
    about h * tan(t) * 2 sin(a / 2): 4.3 m for 180 deg but only 19 cm for 5 deg at
    8 m, and ~2 cm with the drone held 1 m over the printout."""
    a = math.radians(mount_error_deg)
    R_wrong = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]]) @ R_BC_NOSE_UP
    h, tilt = 8.0, math.radians(15)
    above = [TARGET[0], TARGET[1], -h]
    ests = wrong_mount_estimates(R_wrong, [((0, 0, 0), above), ((tilt, 0, 0), above), ((0, tilt, 0), above)])
    expected = h * math.tan(tilt) * 2 * math.sin(a / 2)
    assert np.ptp(ests, axis=0).max() > 0.8 * expected


def test_ray_near_horizon_misses_ground():
    assert intersect_ground([1, 0, 0.05], np.eye(3), np.array([0, 0, -10.0]), 0.0) is None
    assert intersect_ground([0, 0, 1], np.eye(3), np.array([0, 0, 1.0]), 0.0) is None  # below ground


def test_folded_distortion_returns_none():
    # Strong barrel distortion that folds over before the image corner
    cam = CameraModel(K, [-0.30, 0.10, 0.001, -0.001, -0.015], 'plumb_bob', 1280, 720)
    assert cam.pixel_to_ray(640, 360) is not None
    assert cam.pixel_to_ray(100, 80) is None


def test_slerp_and_angle():
    q0 = rot_to_quat(euler_to_rot(0, 0, 0))
    q1 = rot_to_quat(euler_to_rot(0, 0, 1.0))
    np.testing.assert_allclose(angle_between(q0, slerp(q0, q1, 0.25)), 0.25, atol=1e-9)
    np.testing.assert_allclose(angle_between(q0, -q1), 1.0, atol=1e-9)  # double cover
    np.testing.assert_allclose(slerp(q0, -q1, 1.0), q1, atol=1e-9)      # short way round


def test_error_budget_matches_plan():
    # PLAN: 1 deg at 15 m is ~26 cm straight down; 0.5 m altitude error at 20 deg off-center is ~18 cm
    assert ground_error_std(15, 0, math.radians(1), 0, floor=0) == pytest.approx(0.26, abs=0.01)
    d = 15 * math.tan(math.radians(20))
    assert ground_error_std(15, d, 0, 0.5, floor=0) == pytest.approx(0.18, abs=0.01)

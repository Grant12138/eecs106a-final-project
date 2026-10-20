import math
import numpy as np
from drone_toolkit import frames, camera, filters, geometry


def test_down_camera_sees_ground_at_positive_depth():
    R = frames.R_cam_to_world(yaw=0.3, pitch_deg=-90)
    p_cam = R.T @ (np.array([0.5, 0.4, 0.0]) - np.array([0.3, 0.2, 1.5]))
    assert p_cam[2] > 0 and abs(p_cam[2] - 1.5) < 1e-9


def test_forward_camera_optical_z_is_body_x():
    R = frames.R_cam_to_body(0.0)
    assert np.allclose(R @ [0, 0, 1], [1, 0, 0])


def test_quat_roundtrip():
    R = frames.rot_z(0.7) @ frames.rot_y(-0.4) @ frames.rot_x(0.2)
    x, y, z, w = frames.quat_from_matrix(R)
    assert abs(math.hypot(math.hypot(x, y), math.hypot(z, w)) - 1) < 1e-9
    assert abs(frames.yaw_from_quat(*frames.quat_from_yaw(1.1)) - 1.1) < 1e-9


def test_rodrigues_matches_axis_angle():
    R = frames.rodrigues_to_matrix([0, 0, math.pi / 2])
    assert np.allclose(R @ [1, 0, 0], [0, 1, 0])


def test_camera_project_backproject():
    cam = camera.Pinhole(800, 800, 320, 240, 640, 480)
    p = np.array([0.1, -0.05, 2.0])
    assert np.allclose(cam.back_project(cam.project(p), 2.0), p)
    assert abs(cam.range_from_size(160, 0.2) - 1.0) < 1e-9


def test_ground_intersection():
    cam = camera.Pinhole(800, 800, 320, 240, 640, 480)
    R = frames.R_cam_to_world(0.0, -90)
    g = cam.ground_intersection((320, 240), R, [1.0, 2.0, 1.5])
    assert np.allclose(g, [1.0, 2.0, 0.0])


def test_debouncer_and_rate_limiter():
    d = filters.Debouncer(0.5)
    assert not d.update(True, 0.0) and not d.update(True, 0.4) and d.update(True, 0.5)
    assert not d.update(False, 0.6)
    r = filters.RateLimiter([1.0]); r.update([0.0], 0.1)
    assert np.allclose(r.update([5.0], 0.1), [0.1])


def test_geometry():
    assert abs(geometry.wrap_angle(3 * math.pi) - math.pi) < 1e-9 or abs(geometry.wrap_angle(3 * math.pi) + math.pi) < 1e-9
    assert np.linalg.norm(geometry.clip_norm([3, 4, 0], 1.0)) == 1.0
    t = geometry.intercept_time([0, 0], [10, 0], [0, 0], 2.0)
    assert abs(t - 5.0) < 1e-9
    assert abs(geometry.cov_xy_std(np.diag([0.04, 0.01, 1, 1, 1, 1])) - 0.2) < 1e-9

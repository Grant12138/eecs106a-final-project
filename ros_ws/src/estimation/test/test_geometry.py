import math

from estimation.geometry import (
    CAMERA_TOP_TOWARD_NOSE,
    ground_sigma,
    GroundPoint,
    locate_dot,
    locate_on_ground,
    rotation_from_quaternion,
)
import numpy as np
import pytest


def quaternion(roll=0.0, pitch=0.0, yaw=0.0):
    """Hamilton (w, x, y, z) for PX4's yaw, then pitch, then roll (radians)."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return np.array([
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ])


def test_rotation_is_identity_for_level_nose_north():
    assert np.allclose(rotation_from_quaternion([1, 0, 0, 0]), np.eye(3))


def test_yaw_90_points_nose_east():
    R_nb = rotation_from_quaternion(quaternion(yaw=math.radians(90)))
    assert np.allclose(R_nb @ [1, 0, 0], [0, 1, 0])


def test_positive_pitch_raises_nose():
    pitch = math.radians(10)
    R_nb = rotation_from_quaternion(quaternion(pitch=pitch))
    # Nose up means the forward axis has a negative Down component
    assert np.allclose(R_nb @ [1, 0, 0], [math.cos(pitch), 0, -math.sin(pitch)])


def test_rotation_is_orthonormal_for_unnormalized_quaternion():
    R = rotation_from_quaternion([2.0, 0.4, -1.0, 0.3])
    assert np.allclose(R @ R.T, np.eye(3))
    assert np.isclose(np.linalg.det(R), 1.0)


def test_camera_mount_maps_image_top_to_nose():
    # Up in the image is -y in the camera frame
    assert np.allclose(CAMERA_TOP_TOWARD_NOSE @ [0, -1, 0], [1, 0, 0])
    assert np.allclose(CAMERA_TOP_TOWARD_NOSE @ [1, 0, 0], [0, 1, 0])
    assert np.allclose(CAMERA_TOP_TOWARD_NOSE @ [0, 0, 1], [0, 0, 1])


def test_straight_down_from_hover():
    point = locate_on_ground(
        0.0, 0.0, np.eye(3), np.array([10.0, 20.0, -15.0]),
        CAMERA_TOP_TOWARD_NOSE, np.zeros(3), ground_down=0.0)
    assert point.north == pytest.approx(10.0)
    assert point.east == pytest.approx(20.0)
    assert point.height == pytest.approx(15.0)
    assert point.off_vertical == pytest.approx(0.0)


def test_image_top_is_east_when_nose_points_east():
    R_nb = rotation_from_quaternion(quaternion(yaw=math.radians(90)))
    point = locate_on_ground(
        0.0, -0.1, R_nb, np.array([0.0, 0.0, -15.0]),
        CAMERA_TOP_TOWARD_NOSE, np.zeros(3), ground_down=0.0)
    assert point.north == pytest.approx(0.0, abs=1e-9)
    assert point.east == pytest.approx(1.5)


def test_camera_offset_moves_the_sighting():
    # Lens 10 cm forward of and 8 cm below the reference point, nose north
    point = locate_on_ground(
        0.0, 0.0, np.eye(3), np.array([0.0, 0.0, -15.0]),
        CAMERA_TOP_TOWARD_NOSE, np.array([0.10, 0.0, 0.08]), ground_down=0.0)
    assert point.north == pytest.approx(0.10)
    assert point.height == pytest.approx(14.92)


def test_ground_below_origin():
    # Ground 0.25 m below the local origin (D_ground = 0.25)
    point = locate_on_ground(
        0.0, 0.0, np.eye(3), np.array([0.0, 0.0, -11.75]),
        CAMERA_TOP_TOWARD_NOSE, np.zeros(3), ground_down=0.25)
    assert point.height == pytest.approx(12.0)


def test_recovers_targets_seen_from_random_poses():
    rng = np.random.default_rng(0)
    for _ in range(500):
        R_nb = rotation_from_quaternion(quaternion(
            roll=rng.uniform(-0.5, 0.5), pitch=rng.uniform(-0.5, 0.5),
            yaw=rng.uniform(-math.pi, math.pi)))
        p_n = np.array([rng.uniform(-50, 50), rng.uniform(-50, 50), rng.uniform(-15, -2)])
        t_bc = rng.uniform(-0.2, 0.2, 3)
        ground_down = rng.uniform(-0.5, 0.5)
        target = np.array([p_n[0] + rng.uniform(-8, 8), p_n[1] + rng.uniform(-8, 8), ground_down])

        # Project the target into the camera, then locate it again
        c_n = p_n + R_nb @ t_bc
        v_c = CAMERA_TOP_TOWARD_NOSE.T @ R_nb.T @ (target - c_n)
        if v_c[2] <= 0:
            continue  # Behind the camera
        point = locate_on_ground(
            v_c[0] / v_c[2], v_c[1] / v_c[2], R_nb, p_n,
            CAMERA_TOP_TOWARD_NOSE, t_bc, ground_down, max_off_vertical=math.radians(89))
        assert point is not None
        assert point.north == pytest.approx(target[0], abs=1e-6)
        assert point.east == pytest.approx(target[1], abs=1e-6)


def test_rejects_rays_near_the_horizon():
    # Pitched 80 degrees nose down: the camera looks almost straight ahead
    R_nb = rotation_from_quaternion(quaternion(pitch=math.radians(-80)))
    assert locate_on_ground(
        0.0, 0.0, R_nb, np.array([0.0, 0.0, -15.0]),
        CAMERA_TOP_TOWARD_NOSE, np.zeros(3), ground_down=0.0) is None


def test_rejects_camera_at_or_below_ground():
    assert locate_on_ground(
        0.0, 0.0, np.eye(3), np.array([0.0, 0.0, 0.5]),
        CAMERA_TOP_TOWARD_NOSE, np.zeros(3), ground_down=0.0) is None


def test_sigma_grows_with_height_and_angle():
    angle = math.radians(1)
    below = GroundPoint(0.0, 0.0, height=15.0, off_vertical=0.0)
    oblique = GroundPoint(0.0, 0.0, height=15.0, off_vertical=math.radians(60))
    low = GroundPoint(0.0, 0.0, height=0.5, off_vertical=0.0)
    assert ground_sigma(below, angle, 0.05) == pytest.approx(15.0 * angle)
    assert ground_sigma(oblique, angle, 0.05) == pytest.approx(4 * 15.0 * angle)
    assert ground_sigma(low, angle, 0.05) == pytest.approx(0.05)


def test_dot_is_located_without_knowing_the_ground():
    rng = np.random.default_rng(1)
    t_bc = np.array([-0.2, 0.0, 0.1])
    for _ in range(50):
        R_nb = rotation_from_quaternion(quaternion(*rng.uniform(-0.2, 0.2, 2), rng.uniform(-3, 3)))
        p_n = rng.uniform(-5, 5, 3)
        dot = p_n + [*rng.uniform(-0.5, 0.5, 2), rng.uniform(1.0, 4.0)]
        in_camera = CAMERA_TOP_TOWARD_NOSE.T @ (R_nb.T @ (dot - p_n) - t_bc)
        x, y, depth = in_camera[0] / in_camera[2], in_camera[1] / in_camera[2], in_camera[2]
        found = locate_dot(x, y, depth, R_nb, p_n, CAMERA_TOP_TOWARD_NOSE, t_bc)
        assert np.allclose(found, dot)

"""Pixel ray -> ground point in PX4 local NED. See docs/PLAN.md, Estimation.

Frames: PX4 body FRD, local NED, camera optical (x right, y down, z forward).
Quaternions are PX4 order [w, x, y, z], rotating body -> NED.
"""
import math

import numpy as np

# Camera -> body for a down-facing camera with the image top toward the nose:
# x_cam = y_body, y_cam = -x_body, z_cam = z_body (columns are camera axes in body).
R_BC_NOSE_UP = np.array([[0.0, -1.0, 0.0],
                         [1.0, 0.0, 0.0],
                         [0.0, 0.0, 1.0]])


def quat_to_rot(q):
    """[w, x, y, z] -> 3x3 rotation matrix."""
    w, x, y, z = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def rot_to_quat(R):
    """3x3 rotation matrix -> [w, x, y, z] with w >= 0."""
    R = np.asarray(R, float)
    tr = np.trace(R)
    if tr > 0:
        s = 2 * math.sqrt(tr + 1)
        q = [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2 * math.sqrt(1 + R[0, 0] - R[1, 1] - R[2, 2])
        q = [(R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s]
    elif R[1, 1] > R[2, 2]:
        s = 2 * math.sqrt(1 + R[1, 1] - R[0, 0] - R[2, 2])
        q = [(R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s]
    else:
        s = 2 * math.sqrt(1 + R[2, 2] - R[0, 0] - R[1, 1])
        q = [(R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s]
    q = np.array(q)
    return q if q[0] >= 0 else -q


def euler_to_rot(roll, pitch, yaw):
    """Z-Y-X (yaw, pitch, roll) Euler angles in radians -> body-to-NED rotation."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return Rz @ Ry @ Rx


def slerp(q0, q1, a):
    """Spherical interpolation between unit quaternions [w, x, y, z], a in [0, 1]."""
    q0 = np.asarray(q0, float) / np.linalg.norm(q0)
    q1 = np.asarray(q1, float) / np.linalg.norm(q1)
    d = float(q0 @ q1)
    if d < 0:  # take the short way round
        q1, d = -q1, -d
    if d > 0.9995:
        q = q0 + a * (q1 - q0)
        return q / np.linalg.norm(q)
    th = math.acos(d)
    return (math.sin((1 - a) * th) * q0 + math.sin(a * th) * q1) / math.sin(th)


def angle_between(q0, q1):
    """Rotation angle (rad) between two attitudes [w, x, y, z]."""
    d = abs(float(np.asarray(q0, float) @ np.asarray(q1, float)))
    d /= np.linalg.norm(q0) * np.linalg.norm(q1)
    return 2 * math.acos(min(d, 1.0))


def camera_pose(R_nb, p_n, R_bc, t_bc):
    """Camera rotation (camera -> NED) and position in NED."""
    return R_nb @ R_bc, np.asarray(p_n, float) + R_nb @ np.asarray(t_bc, float)


def intersect_ground(ray_c, R_nc, c_n, d_ground, min_ray_down=0.1):
    """Intersect a camera ray with the plane D = d_ground.

    Returns the ground point (N, E, D), or None if the ray points less than
    min_ray_down (unit-vector D component) toward the ground or the camera is
    at or below it.
    """
    r_n = R_nc @ np.asarray(ray_c, float)
    r_n = r_n / np.linalg.norm(r_n)
    height = d_ground - c_n[2]
    if r_n[2] < min_ray_down or height <= 0:
        return None
    s = height / r_n[2]
    return c_n + s * r_n


def ground_error_std(height, horizontal_dist, angle_std, height_std, floor=0.03):
    """1-sigma horizontal error (m) of one ground point, per the PLAN error budget.

    height: camera height above ground (m)
    horizontal_dist: camera-to-point horizontal distance (m); height error matters off-nadir
    angle_std: combined pixel + attitude + mount angle error (rad)
    height_std: altitude error (m)
    """
    h = max(height, 1e-3)
    ang = h * angle_std * (1 + (horizontal_dist / h) ** 2)  # slant range grows off-nadir
    alt = height_std * horizontal_dist / h
    return math.sqrt(floor ** 2 + ang ** 2 + alt ** 2)

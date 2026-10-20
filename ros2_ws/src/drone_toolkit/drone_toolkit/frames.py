"""Rotation helpers. Conventions:
- world/odom: x forward (east-ish), y left, z up.
- body (base_link): x forward, y left, z up. Yaw positive = counter-clockwise seen from above.
- camera_fwd: like body but attached to the camera; camera_pitch_deg 0 = forward, -90 = straight down.
- camera_optical: x right, y down, z forward (OpenCV)."""
import math
import numpy as np

# optical -> camera_fwd (x_fwd = z_opt, y_fwd = -x_opt, z_fwd = -y_opt)
R_OPT_TO_FWD = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=float)
R_FWD_TO_OPT = R_OPT_TO_FWD.T


def rot_z(yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def rot_y(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_x(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def R_body_to_world(yaw: float) -> np.ndarray:
    return rot_z(yaw)


def R_world_to_body(yaw: float) -> np.ndarray:
    return rot_z(yaw).T


def R_cam_to_body(pitch_deg: float) -> np.ndarray:
    """camera_optical -> body for a camera pitched about body y.
    Nose-down (negative pitch_deg) is a negative rotation about +y in a z-up frame."""
    return rot_y(-math.radians(pitch_deg)) @ R_OPT_TO_FWD


def R_cam_to_world(yaw: float, pitch_deg: float) -> np.ndarray:
    return R_body_to_world(yaw) @ R_cam_to_body(pitch_deg)


def cam_to_world(p_cam, drone_pos, yaw: float, pitch_deg: float) -> np.ndarray:
    """Point in camera_optical frame -> world frame."""
    return np.asarray(drone_pos, float) + R_cam_to_world(yaw, pitch_deg) @ np.asarray(p_cam, float)


def world_to_body_vel(v_world, yaw: float) -> np.ndarray:
    return R_world_to_body(yaw) @ np.asarray(v_world, float)


def yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def quat_from_yaw(yaw: float):
    """Returns (x, y, z, w)."""
    return (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))


def quat_from_matrix(R: np.ndarray):
    """Rotation matrix -> (x, y, z, w). Robust Shepperd method."""
    R = np.asarray(R, float)
    tr = np.trace(R)
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        return ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s)
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k]) * 2
    q = [0.0, 0.0, 0.0, 0.0]
    q[i] = 0.25 * s
    q[j] = (R[j, i] + R[i, j]) / s
    q[k] = (R[k, i] + R[i, k]) / s
    q[3] = (R[k, j] - R[j, k]) / s
    return tuple(q)


def rodrigues_to_matrix(rvec) -> np.ndarray:
    """Axis-angle (3,) -> rotation matrix, no OpenCV dependency."""
    r = np.asarray(rvec, float).reshape(3)
    th = np.linalg.norm(r)
    if th < 1e-12:
        return np.eye(3)
    k = r / th
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K

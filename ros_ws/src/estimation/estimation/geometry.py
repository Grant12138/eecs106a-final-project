"""
Turn a detection ray into a point on the ground, in PX4's local NED frame.

Frames, all right-handed:
- Camera: x right in the image, y down in the image, z out of the lens.
- Body (PX4 FRD): x forward, y right, z down. Its origin is the point whose
  position PX4 reports (the EKF reference point).
- Local NED: x north, y east, z down, origin set by PX4's EKF at startup.

Naming: R_ab rotates a vector from frame b into frame a, and t_ab is the
position of frame b's origin written in frame a.
"""

from dataclasses import dataclass
import math
from typing import Optional

import numpy as np


# Camera mounted pointing down with the top of the image toward the nose:
# camera x = body right, camera y = body backward, camera z = body down.
CAMERA_TOP_TOWARD_NOSE = np.array([
    [0.0, -1.0, 0.0],
    [1.0, 0.0, 0.0],
    [0.0, 0.0, 1.0],
])


def rotation_from_quaternion(q) -> np.ndarray:
    """
    Convert a Hamilton quaternion (w, x, y, z) to a rotation matrix.

    For PX4's VehicleAttitude.q, the result is R_nb (FRD body to NED).
    """
    w, x, y, z = np.asarray(q, dtype=float) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


@dataclass(frozen=True)
class GroundPoint:
    """Where a ray meets the ground, and how the ray got there."""

    north: float
    east: float
    # Camera height above the ground plane (m)
    height: float
    # Angle between the ray and straight down (rad)
    off_vertical: float


def locate_on_ground(
    ray_x: float,
    ray_y: float,
    R_nb: np.ndarray,
    p_n: np.ndarray,
    R_bc: np.ndarray,
    t_bc: np.ndarray,
    ground_down: float,
    max_off_vertical: float = math.radians(70.0),
) -> Optional[GroundPoint]:
    """
    Intersect a camera ray with the flat ground at Down = ground_down.

    ray_x, ray_y: undistorted ray [ray_x, ray_y, 1] in the camera frame.
    R_nb: drone attitude (body to NED). p_n: reference point position (NED).
    R_bc, t_bc: camera rotation and position relative to the body.
    Returns None if the ray can't hit the ground in front of the camera, or
    hits it too close to the horizon to be trusted.
    """
    r_n = R_nb @ (R_bc @ np.array([ray_x, ray_y, 1.0]))
    c_n = np.asarray(p_n, dtype=float) + R_nb @ np.asarray(t_bc, dtype=float)

    height = ground_down - c_n[2]
    cos_off_vertical = r_n[2] / np.linalg.norm(r_n)
    if height <= 0.0 or cos_off_vertical <= math.cos(max_off_vertical):
        return None

    s = height / r_n[2]
    return GroundPoint(
        north=float(c_n[0] + s * r_n[0]),
        east=float(c_n[1] + s * r_n[1]),
        height=float(height),
        off_vertical=float(math.acos(min(1.0, cos_off_vertical))),
    )


def locate_dot(
    ray_x: float,
    ray_y: float,
    depth: float,
    R_nb: np.ndarray,
    p_n: np.ndarray,
    R_bc: np.ndarray,
    t_bc: np.ndarray,
) -> np.ndarray:
    """
    Return the point (NED) at a known depth along a camera ray.

    Unlike locate_on_ground, this doesn't need to know where the ground is.
    The depth is measured along the camera's z axis (m); for the center dot
    it's the dot's real radius divided by TargetDetection.dot_radius.
    """
    c_n = np.asarray(p_n, dtype=float) + R_nb @ np.asarray(t_bc, dtype=float)
    return c_n + depth * (R_nb @ (R_bc @ np.array([ray_x, ray_y, 1.0])))


def ground_sigma(
    point: GroundPoint, angle_sigma: float, min_sigma: float
) -> float:
    """
    1-sigma ground error of a sighting, per axis (m).

    An angle error d_theta in the ray moves the ground point by about
    height * d_theta / cos(theta)^2, where theta is the ray's angle from
    straight down. Straight down this is height * d_theta, so the variance
    grows with height squared. min_sigma covers pixel and timing error near
    the ground.
    """
    cos_theta = math.cos(point.off_vertical)
    return max(min_sigma, point.height * angle_sigma / (cos_theta * cos_theta))

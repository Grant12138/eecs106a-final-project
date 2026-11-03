"""Camera intrinsics: load a ROS camera_info YAML and map pixels to rays.

Supported distortion models (ROS names):
  plumb_bob            5 coefficients (OpenCV k1 k2 p1 p2 k3)
  rational_polynomial  8 coefficients (OpenCV k1 k2 p1 p2 k3 k4 k5 k6)
  equidistant          4 coefficients (OpenCV fisheye k1 k2 k3 k4)
"""
import cv2
import numpy as np
import yaml

_CRITERIA = (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 100, 1e-10)
FISHEYE_MODELS = ('equidistant', 'fisheye')
PINHOLE_MODELS = ('plumb_bob', 'rational_polynomial')


class CameraModel:
    def __init__(self, K, dist, model='plumb_bob', width=0, height=0):
        if model not in FISHEYE_MODELS + PINHOLE_MODELS:
            raise ValueError(f'unsupported distortion model: {model}')
        self.K = np.asarray(K, float).reshape(3, 3)
        self.dist = np.asarray(dist, float).ravel()
        self.model = model
        self.width = int(width)
        self.height = int(height)

    @classmethod
    def from_yaml(cls, path):
        """Read the camera_info YAML written by camera_calibration / our ChArUco tool."""
        with open(path) as f:
            d = yaml.safe_load(f)
        return cls(
            K=d['camera_matrix']['data'],
            dist=d['distortion_coefficients']['data'],
            model=d.get('distortion_model', 'plumb_bob'),
            width=d.get('image_width', 0),
            height=d.get('image_height', 0),
        )

    @property
    def is_fisheye(self):
        return self.model in FISHEYE_MODELS

    @property
    def focal_px(self):
        return float(0.5 * (self.K[0, 0] + self.K[1, 1]))

    def pixel_to_ray(self, u, v, max_reproj_px=0.5):
        """Raw pixel -> ray [x, y, 1] in the camera optical frame (x right, y down, z forward).

        OpenCV's iterative undistortion can silently converge to a wrong point
        where a strong distortion model folds over (image corners of a wide
        lens), so the result is reprojected and None is returned if it does
        not land within max_reproj_px of (u, v).
        """
        pts = np.array([[[u, v]]], dtype=np.float64)
        if self.is_fisheye:
            xy = cv2.fisheye.undistortPoints(pts, self.K, self.dist, criteria=_CRITERIA)
        else:
            xy = cv2.undistortPointsIter(pts, self.K, self.dist, None, None, _CRITERIA)
        x, y = xy.reshape(2)
        ray = np.array([x, y, 1.0])
        if np.linalg.norm(self.ray_to_pixel(ray) - (u, v)) > max_reproj_px:
            return None
        return ray

    def ray_to_pixel(self, ray):
        """Ray in the camera optical frame -> raw pixel (u, v). Inverse of pixel_to_ray."""
        p = np.asarray(ray, float).reshape(1, 1, 3)
        if self.is_fisheye:
            uv, _ = cv2.fisheye.projectPoints(p, np.zeros(3), np.zeros(3), self.K, self.dist)
        else:
            uv, _ = cv2.projectPoints(p, np.zeros(3), np.zeros(3), self.K, self.dist)
        return uv.reshape(2)

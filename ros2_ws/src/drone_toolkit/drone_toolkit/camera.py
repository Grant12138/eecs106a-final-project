"""Pinhole camera helpers (OpenCV optical frame: x right, y down, z forward)."""
from dataclasses import dataclass
import numpy as np


@dataclass
class Pinhole:
    fx: float; fy: float; cx: float; cy: float
    width: int = 0; height: int = 0

    @classmethod
    def from_K(cls, K, width=0, height=0):
        K = np.asarray(K, float).reshape(3, 3)
        return cls(K[0, 0], K[1, 1], K[0, 2], K[1, 2], width, height)

    @property
    def K(self) -> np.ndarray:
        return np.array([[self.fx, 0, self.cx], [0, self.fy, self.cy], [0, 0, 1]])

    def project(self, p_cam) -> np.ndarray:
        p = np.asarray(p_cam, float)
        return np.array([self.fx * p[0] / p[2] + self.cx, self.fy * p[1] / p[2] + self.cy])

    def back_project(self, uv, depth: float) -> np.ndarray:
        u, v = uv
        return np.array([(u - self.cx) * depth / self.fx, (v - self.cy) * depth / self.fy, depth])

    def ray(self, uv) -> np.ndarray:
        r = self.back_project(uv, 1.0)
        return r / np.linalg.norm(r)

    def range_from_size(self, size_px: float, size_m: float) -> float:
        """Depth of a fronto-parallel object of known physical size."""
        return self.fx * size_m / max(size_px, 1e-6)

    def in_image(self, uv, margin_px: float = 0.0) -> bool:
        u, v = uv
        return margin_px <= u < self.width - margin_px and margin_px <= v < self.height - margin_px

    def pixel_error_to_metres(self, px_err: float, depth: float) -> float:
        return px_err * depth / self.fx

    def ground_intersection(self, uv, R_cam_to_world, cam_pos_world, ground_z: float = 0.0):
        """Intersect a pixel ray with the horizontal plane z = ground_z. Returns None if parallel/above."""
        d = R_cam_to_world @ self.ray(uv)
        if abs(d[2]) < 1e-9:
            return None
        t = (ground_z - cam_pos_world[2]) / d[2]
        return None if t <= 0 else np.asarray(cam_pos_world, float) + t * d

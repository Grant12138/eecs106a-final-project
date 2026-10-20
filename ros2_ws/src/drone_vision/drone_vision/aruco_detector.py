"""ArUco target detection and relative pose estimation (pure OpenCV, no ROS)."""
from dataclasses import dataclass
from typing import List, Optional

import cv2
import numpy as np


@dataclass
class Detection:
    marker_id: int
    rvec: np.ndarray          # (3,) Rodrigues, camera frame
    tvec: np.ndarray          # (3,) metres, camera frame
    corners: np.ndarray       # (4, 2) px
    pixel_size: float         # mean side length in px
    reprojection_error: float # px RMS

    def covariance(self, base_px_std: float = 1.0) -> np.ndarray:
        """Heuristic 6x6 covariance: position noise grows with range and with
        pixel noise relative to marker size. Rotation terms are left large."""
        depth = float(self.tvec[2])
        px_rel = (base_px_std + self.reprojection_error) / max(self.pixel_size, 1.0)
        sigma_xy = max(0.005, depth * px_rel)          # lateral
        sigma_z = max(0.01, 2.0 * depth * px_rel)      # range is worse
        cov = np.diag([sigma_xy**2, sigma_xy**2, sigma_z**2, 0.1, 0.1, 0.1])
        return cov


class ArucoDetector:
    def __init__(self, camera_matrix: np.ndarray, dist_coeffs: np.ndarray,
                 marker_length_m: float, dictionary=cv2.aruco.DICT_4X4_50):
        self.K = np.asarray(camera_matrix, dtype=np.float64)
        self.D = np.asarray(dist_coeffs, dtype=np.float64)
        self.marker_length = float(marker_length_m)
        self.dictionary = cv2.aruco.getPredefinedDictionary(dictionary)
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector = cv2.aruco.ArucoDetector(self.dictionary, params)
        half = self.marker_length / 2.0
        self.obj_pts = np.array([[-half, half, 0], [half, half, 0],
                                 [half, -half, 0], [-half, -half, 0]], dtype=np.float64)

    def detect(self, image_bgr: np.ndarray, target_id: Optional[int] = None) -> List[Detection]:
        gray = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.detector.detectMarkers(gray)
        out: List[Detection] = []
        if ids is None:
            return out
        for c, i in zip(corners, ids.flatten()):
            if target_id is not None and int(i) != target_id:
                continue
            img_pts = c.reshape(4, 2).astype(np.float64)
            ok, rvec, tvec = cv2.solvePnP(self.obj_pts, img_pts, self.K, self.D,
                                          flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if not ok:
                continue
            proj, _ = cv2.projectPoints(self.obj_pts, rvec, tvec, self.K, self.D)
            err = float(np.sqrt(np.mean(np.sum((proj.reshape(4, 2) - img_pts) ** 2, axis=1))))
            side = float(np.mean(np.linalg.norm(np.roll(img_pts, -1, axis=0) - img_pts, axis=1)))
            out.append(Detection(int(i), rvec.flatten(), tvec.flatten(), img_pts, side, err))
        return out

    def draw(self, image_bgr: np.ndarray, detections: List[Detection]) -> np.ndarray:
        img = image_bgr.copy()
        for d in detections:
            cv2.aruco.drawDetectedMarkers(img, [d.corners.reshape(1, 4, 2).astype(np.float32)],
                                          np.array([[d.marker_id]]))
            cv2.drawFrameAxes(img, self.K, self.D, d.rvec, d.tvec, self.marker_length * 0.5)
        return img

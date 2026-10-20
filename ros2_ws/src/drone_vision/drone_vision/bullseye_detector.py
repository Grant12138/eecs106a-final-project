"""Red concentric-circle (bullseye) detector. Stretch goal; stub with a workable baseline."""
from dataclasses import dataclass
from typing import Optional

import cv2
import numpy as np


@dataclass
class BullseyeDetection:
    center_px: np.ndarray   # (2,)
    radius_px: float
    n_rings: int


class BullseyeDetector:
    """HSV threshold on red -> contours -> keep nested near-circular contours
    sharing a centre. Range is recovered from the known outer radius."""

    def __init__(self, outer_radius_m: float, min_area_px: int = 200):
        self.outer_radius = outer_radius_m
        self.min_area = min_area_px

    def detect(self, image_bgr: np.ndarray) -> Optional[BullseyeDetection]:
        hsv = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2HSV)
        m1 = cv2.inRange(hsv, (0, 90, 60), (10, 255, 255))
        m2 = cv2.inRange(hsv, (170, 90, 60), (180, 255, 255))
        mask = cv2.morphologyEx(m1 | m2, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        contours, _ = cv2.findContours(mask, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
        circles = []
        for c in contours:
            area = cv2.contourArea(c)
            if area < self.min_area:
                continue
            (x, y), r = cv2.minEnclosingCircle(c)
            circularity = area / (np.pi * r * r + 1e-9)
            if circularity > 0.7:
                circles.append((x, y, r))
        if not circles:
            return None
        circles.sort(key=lambda t: -t[2])
        x0, y0, r0 = circles[0]
        rings = [c for c in circles if np.hypot(c[0] - x0, c[1] - y0) < 0.2 * r0]
        if len(rings) < 2:
            return None
        cx = float(np.mean([c[0] for c in rings]))
        cy = float(np.mean([c[1] for c in rings]))
        return BullseyeDetection(np.array([cx, cy]), r0, len(rings))

    def to_camera_xyz(self, det: BullseyeDetection, K: np.ndarray) -> np.ndarray:
        fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
        z = fx * self.outer_radius / max(det.radius_px, 1.0)
        x = (det.center_px[0] - cx) * z / fx
        y = (det.center_px[1] - cy) * z / fy
        return np.array([x, y, z])

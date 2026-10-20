import numpy as np
import pytest
cv2 = pytest.importorskip('cv2')
from drone_vision.aruco_detector import ArucoDetector


def test_detects_synthetic_marker_and_recovers_range():
    K = np.array([[800.0, 0, 320], [0, 800.0, 240], [0, 0, 1]])
    det = ArucoDetector(K, np.zeros(5), marker_length_m=0.2)
    marker = cv2.aruco.generateImageMarker(det.dictionary, 0, 160)   # 160 px = 0.2 m -> z = 800*0.2/160 = 1.0 m
    img = np.full((480, 640), 255, np.uint8)
    img[240 - 80:240 + 80, 320 - 80:320 + 80] = marker
    out = det.detect(cv2.cvtColor(img, cv2.COLOR_GRAY2BGR))
    assert len(out) == 1 and out[0].marker_id == 0
    assert abs(out[0].tvec[2] - 1.0) < 0.05
    assert abs(out[0].tvec[0]) < 0.02 and abs(out[0].tvec[1]) < 0.02

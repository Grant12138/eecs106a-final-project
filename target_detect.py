import cv2
import numpy as np


def detect_circle(cv_img, ref_w=None, ref_h=None, K=None):
    """
    输入:
        cv_img : BGR 图像 (numpy array)
        ref_w, ref_h : 用来计算 Hough 的 minRadius/maxRadius 的参考宽高。
                       默认用图像大小；想完全复现原来的结果，
                       就传入当时 Qt 控件的 self.width() / self.height()
        K : 可选，3x3 相机内参矩阵(标定得到)。传入时 cx, cy 取自 K，
            否则用图像中心 (w/2, h/2) 近似
    输出:
        dict:
            center : (u, v) 圆心像素坐标 (原图坐标)
            radius : 半径(像素)
            cx, cy : 主点
            size   : (w, h)
            source : "color" 或 "hough"，表示最终结果来自哪一步
        没找到圆返回 None
    """
    if cv_img is None or cv_img.size == 0:
        return None

    orig_h, orig_w = cv_img.shape[:2]

    # 主点：有标定的 K 就用 K，否则近似为图像中心
    if K is not None:
        cx_img, cy_img = float(K[0, 2]), float(K[1, 2])
    else:
        cx_img, cy_img = orig_w / 2.0, orig_h / 2.0

    # ---------- 1. Hough 粗定位 ----------
    ref_w = ref_w or orig_w
    ref_h = ref_h or orig_h
    short_side = min(ref_w, ref_h)

    gray = cv2.cvtColor(cv_img, cv2.COLOR_BGR2GRAY)
    gray_blurred = cv2.medianBlur(gray, 5)

    circles = cv2.HoughCircles(
        gray_blurred,
        cv2.HOUGH_GRADIENT,
        dp=1,
        minDist=50,
        param1=100,
        param2=25,
        minRadius=int(max(short_side / 25, 20)),
        maxRadius=int(max(short_side / 2, 30)),
    )
    if circles is None:
        return None

    circles = np.around(circles)
    x_orig, y_orig, rough_r = map(float, circles[0][0])
    r_orig = rough_r
    source = "hough"

    # ---------- 2. 框选：比 Hough 圆稍大一圈 ----------
    margin = 20
    crop_r = int(rough_r) + margin
    x1 = max(0, int(x_orig - crop_r))
    y1 = max(0, int(y_orig - crop_r))
    x2 = min(orig_w, int(x_orig + crop_r))
    y2 = min(orig_h, int(y_orig + crop_r))
    local_bgr = cv_img[y1:y2, x1:x2]

    # ---------- 3. 区域内颜色 + 轮廓精修 ----------
    if local_bgr.size > 0:
        hsv = cv2.cvtColor(local_bgr, cv2.COLOR_BGR2HSV)

        # 饱和度掩码：跳过低饱和区域
        _, mask_s = cv2.threshold(hsv[:, :, 1], 60, 255, cv2.THRESH_BINARY)

        # 只认黄色和红色（红色在 HSV 里跨越 0/180，所以两段）
        mask_yellow = cv2.inRange(hsv, np.array([15, 60, 50]), np.array([35, 255, 255]))
        mask_red1 = cv2.inRange(hsv, np.array([0, 60, 50]), np.array([10, 255, 255]))
        mask_red2 = cv2.inRange(hsv, np.array([170, 60, 50]), np.array([180, 255, 255]))

        mask = cv2.bitwise_or(mask_yellow, cv2.bitwise_or(mask_red1, mask_red2))
        mask = cv2.bitwise_and(mask, mask_s)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if contours:
            c = max(contours, key=cv2.contourArea)
            (lx, ly), radius_val = cv2.minEnclosingCircle(c)
            # 局部坐标 -> 原图坐标
            x_orig, y_orig = lx + x1, ly + y1
            r_orig = float(radius_val)
            source = "color"
        # 找不到轮廓就保留 Hough 的结果（回退）

    return {
        "center": (float(x_orig), float(y_orig)),
        "radius": float(r_orig),
        "cx": cx_img,
        "cy": cy_img,
        "size": (orig_w, orig_h),
        "source": source,
    }
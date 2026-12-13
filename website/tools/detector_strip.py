"""Make the detector pipeline figure for the website.

Re-creates the bullseye detector's first steps (docs/PLAN.md, Perception) in
Python on one frame of the onboard flight video, and saves one image per step:
redness, mask, fitted ellipses, grouped rings + center.

This is an illustration of the method, not the onboard C++ detector.

Usage: python3 detector_strip.py <frame.jpg> <out_dir> [x0 y0 x1 y1]
"""
import sys
from pathlib import Path

import cv2
import numpy as np


def redness_map(bgr):
    b, g, r = [c.astype(np.float32) for c in cv2.split(bgr)]
    red = (r - np.maximum(g, b)) / np.maximum(r, 1.0)
    red[r < 40] = 0.0
    return np.clip(red, 0.0, 1.0)


def red_mask(red):
    img = (red * 255).astype(np.uint8)
    t, _ = cv2.threshold(img, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    t = max(t, int(0.25 * 255))
    mask = (img > t).astype(np.uint8) * 255
    k = np.ones((3, 3), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)
    return mask


def fit_ellipses(mask, min_points=20):
    h, w = mask.shape
    contours, _ = cv2.findContours(mask, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
    fits = []
    for c in contours:
        if len(c) < min_points:
            continue
        x, y, cw, ch = cv2.boundingRect(c)
        if x <= 0 or y <= 0 or x + cw >= w or y + ch >= h:
            continue  # touches the frame edge
        (cx, cy), (a, b), ang = cv2.fitEllipse(c)
        major, minor = max(a, b) / 2, min(a, b) / 2
        if minor < 1 or major / minor > 2.5:
            continue
        # RMS distance of contour points from the ellipse, approximated radially
        pts = c.reshape(-1, 2).astype(np.float32) - (cx, cy)
        th = np.deg2rad(ang)
        rot = np.array([[np.cos(th), np.sin(th)], [-np.sin(th), np.cos(th)]])
        p = pts @ rot.T
        rr = np.hypot(p[:, 0] / (a / 2), p[:, 1] / (b / 2))
        rms = np.sqrt(np.mean(((rr - 1) * (major + minor) / 2) ** 2))
        if rms > max(1.0, 0.05 * (major + minor) / 2):
            continue
        fits.append(((cx, cy), (a, b), ang))
    return fits


def group_rings(fits):
    fits = sorted(fits, key=lambda e: e[1][0] + e[1][1])
    best = []
    for i, start in enumerate(fits):
        group = [start]
        for e in fits[i + 1:]:
            last = group[-1]
            r = (e[1][0] + e[1][1]) / 4
            if np.hypot(e[0][0] - last[0][0], e[0][1] - last[0][1]) <= max(2.0, 0.15 * r):
                if (e[1][0] + e[1][1]) > (last[1][0] + last[1][1]) * 1.05:
                    group.append(e)
        if len(group) > len(best):
            best = group
    return best


def main():
    src, out = Path(sys.argv[1]), Path(sys.argv[2])
    out.mkdir(parents=True, exist_ok=True)
    img = cv2.imread(str(src))
    if len(sys.argv) == 7:
        x0, y0, x1, y1 = map(int, sys.argv[3:7])
        img = img[y0:y1, x0:x1]

    red = redness_map(img)
    mask = red_mask(red)
    fits = fit_ellipses(mask)
    rings = group_rings(fits)

    cv2.imwrite(str(out / "1_input.jpg"), img)
    cv2.imwrite(str(out / "2_redness.jpg"), cv2.applyColorMap((red * 255).astype(np.uint8), cv2.COLORMAP_INFERNO))
    cv2.imwrite(str(out / "3_mask.png"), mask)

    ell = img.copy() // 2 + 64
    for e in fits:
        cv2.ellipse(ell, e, (255, 255, 0), 2, cv2.LINE_AA)
    cv2.imwrite(str(out / "4_ellipses.jpg"), ell)

    grp = img.copy()
    for e in rings:
        cv2.ellipse(grp, e, (0, 255, 255), 2, cv2.LINE_AA)
    if rings:
        cx, cy = map(int, map(round, rings[0][0]))
        cv2.drawMarker(grp, (cx, cy), (255, 255, 0), cv2.MARKER_CROSS, 22, 2, cv2.LINE_AA)
    cv2.imwrite(str(out / "5_center.jpg"), grp)

    print(f"ellipses kept: {len(fits)}, ring edges grouped: {len(rings)}")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""
Calibrate the camera from frames of the ChArUco board, comparing lens models.

Every fifth frame is held out: each model is fitted on the other frames and
scored on the held-out ones. A model with more coefficients always fits its
own frames better, so only the held-out error shows whether it's really better.

Compare the models:

    python3 calibrate_charuco.py frames/ --square 0.115 --marker 0.090

Then write the chosen one as a camera_info file for camera_ros:

    python3 calibrate_charuco.py frames/ --square 0.115 --marker 0.090 \
        --write plumb_bob --output camera_info.yaml

--square and --marker are one square's side and one marker's side in meters,
measured on the board. Needs OpenCV 4.8 or newer for the board's legacy layout,
so run it on the Mac (pixi shell), not on the Pi.
"""

import argparse
import glob
import os
import sys

import cv2
import numpy as np

# Model name: (ROS distortion_model, what it fits)
MODELS = {
    'k2': ('plumb_bob', 'k1, k2, tangential (k3 = 0, like Kalibr and camera_calibration -k 2)'),
    'plumb_bob': ('plumb_bob', 'k1, k2, k3, tangential'),
    'rational': ('rational_polynomial', 'k1 to k6, tangential'),
    'fisheye': ('equidistant', 'k1 to k4 (the detector cannot use this model yet)'),
}
PINHOLE_FLAGS = {'k2': cv2.CALIB_FIX_K3, 'plumb_bob': 0, 'rational': cv2.CALIB_RATIONAL_MODEL}
COEFFICIENT_COUNT = {'k2': 5, 'plumb_bob': 5, 'rational': 8, 'fisheye': 4}


def make_board(args):
    if not hasattr(cv2.aruco, 'CharucoDetector'):
        sys.exit(f'OpenCV {cv2.__version__} is too old: this needs 4.8 or newer')
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, args.dictionary))
    board = cv2.aruco.CharucoBoard(
        (args.squares_x, args.squares_y), args.square, args.marker, dictionary)
    # The Boston Dynamics board uses OpenCV's layout from before 4.6
    board.setLegacyPattern(not args.new_layout)
    return board


def detect(paths, board, min_corners):
    """Return (frames, image size); each frame is (path, board points, image points)."""
    detector = cv2.aruco.CharucoDetector(board)
    frames, size = [], None
    for path in paths:
        image = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
        if image is None:
            print(f'  {os.path.basename(path)}: not an image, skipped')
            continue
        image_size = (image.shape[1], image.shape[0])
        if size is None:
            size = image_size
        elif image_size != size:
            sys.exit(f'{path} is {image_size}, but earlier frames are {size}')
        corners, ids, _, _ = detector.detectBoard(image)
        found = 0 if ids is None else len(ids)
        if found < min_corners:
            print(f'  {os.path.basename(path)}: {found} corners, skipped')
            continue
        board_points, image_points = board.matchImagePoints(corners, ids)
        frames.append((path, board_points.reshape(-1, 3).astype(np.float64),
                       image_points.reshape(-1, 2).astype(np.float64)))
    return frames, size


def calibrate(model, frames, size):
    """Fit a lens model. Returns (RMS error on these frames in px, K, D)."""
    criteria = (cv2.TERM_CRITERIA_COUNT + cv2.TERM_CRITERIA_EPS, 200, 1e-10)
    if model == 'fisheye':
        rms, K, D, _, _ = cv2.fisheye.calibrate(
            [f[1].reshape(-1, 1, 3) for f in frames], [f[2].reshape(-1, 1, 2) for f in frames],
            size, np.zeros((3, 3)), np.zeros((4, 1)),
            flags=cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_FIX_SKEW,
            criteria=criteria)
    else:
        rms, K, D, _, _ = cv2.calibrateCamera(
            [f[1].astype(np.float32) for f in frames], [f[2].astype(np.float32) for f in frames],
            size, None, None, flags=PINHOLE_FLAGS[model], criteria=criteria)
    return rms, K, D.ravel()[:COEFFICIENT_COUNT[model]]


def reprojection_rms(model, K, D, frames):
    """RMS error (px) on frames the model wasn't fitted to; each frame's pose is solved."""
    errors = []
    for _, board_points, image_points in frames:
        if model == 'fisheye':
            normalized = cv2.fisheye.undistortPoints(image_points.reshape(-1, 1, 2), K, D)
            _, rvec, tvec = cv2.solvePnP(board_points, normalized.reshape(-1, 2), np.eye(3), None)
            projected, _ = cv2.fisheye.projectPoints(
                board_points.reshape(-1, 1, 3), rvec, tvec, K, D)
        else:
            _, rvec, tvec = cv2.solvePnP(board_points, image_points, K, D)
            projected, _ = cv2.projectPoints(board_points, rvec, tvec, K, D)
        errors.append(projected.reshape(-1, 2) - image_points)
    errors = np.concatenate(errors)
    return float(np.sqrt(np.mean(np.sum(errors ** 2, axis=1))))


def report_coverage(frames, size, path):
    """Save a picture of every detected corner, and say how much of the image they reach."""
    width, height = size
    canvas = np.full((height, width, 3), 255, np.uint8)
    points = np.concatenate([f[2] for f in frames])
    for x, y in points:
        cv2.circle(canvas, (int(round(x)), int(round(y))), 3, (0, 0, 255), -1)
    cols, rows = 8, 5
    for i in range(1, cols):
        cv2.line(canvas, (i * width // cols, 0), (i * width // cols, height), (200, 200, 200), 1)
    for j in range(1, rows):
        cv2.line(canvas, (0, j * height // rows), (width, j * height // rows), (200, 200, 200), 1)
    cv2.imwrite(path, canvas)

    cells = {(min(int(x * cols / width), cols - 1), min(int(y * rows / height), rows - 1))
             for x, y in points}
    margin = 0.05
    edges = {
        'left': points[:, 0].min() < margin * width,
        'right': points[:, 0].max() > (1 - margin) * width,
        'top': points[:, 1].min() < margin * height,
        'bottom': points[:, 1].max() > (1 - margin) * height,
    }
    missing = [name for name, reached in edges.items() if not reached]
    print(f'Corners cover {len(cells)} of {cols * rows} image cells (picture: {path})')
    if missing:
        print(f'  Not within 5% of the {", ".join(missing)} edge(s). Distortion is strongest '
              'at the edges, so record more frames with the board there')


def write_camera_info(path, model, K, D, size, camera_name):
    def row_list(values):
        return '[' + ', '.join(f'{v:.8g}' for v in values) + ']'

    P = np.hstack([K, np.zeros((3, 1))])
    text = (
        f'# Written by calibrate_charuco.py ({model} model)\n'
        f'image_width: {size[0]}\n'
        f'image_height: {size[1]}\n'
        f'camera_name: {camera_name}\n'
        'camera_matrix:\n  rows: 3\n  cols: 3\n'
        f'  data: {row_list(K.ravel())}\n'
        f'distortion_model: {MODELS[model][0]}\n'
        f'distortion_coefficients:\n  rows: 1\n  cols: {len(D)}\n'
        f'  data: {row_list(D)}\n'
        'rectification_matrix:\n  rows: 3\n  cols: 3\n'
        f'  data: {row_list(np.eye(3).ravel())}\n'
        'projection_matrix:\n  rows: 3\n  cols: 4\n'
        f'  data: {row_list(P.ravel())}\n')
    with open(path, 'w') as f:
        f.write(text)
    print(f'Wrote {path}')
    if model == 'fisheye':
        print('  Note: target_detector rejects the equidistant (fisheye) model for now')


def main():
    parser = argparse.ArgumentParser(
        description=__doc__.split('\n\n')[0], formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('folder', help='folder of PNG or JPEG frames')
    parser.add_argument('--square', type=float, required=True, help='square side (m)')
    parser.add_argument('--marker', type=float, required=True, help='marker side (m)')
    parser.add_argument('--squares-x', type=int, default=9, help='squares along the long side')
    parser.add_argument('--squares-y', type=int, default=4, help='squares along the short side')
    parser.add_argument('--dictionary', default='DICT_4X4_50')
    parser.add_argument('--new-layout', action='store_true',
                        help="use OpenCV's newer board layout instead of the legacy one")
    parser.add_argument('--min-corners', type=int, default=8,
                        help='skip frames with fewer chessboard corners')
    parser.add_argument('--holdout-every', type=int, default=5,
                        help='hold out every Nth frame for scoring')
    parser.add_argument('--models', default='k2,plumb_bob,rational,fisheye')
    parser.add_argument('--write', choices=MODELS, help='write this model as camera_info')
    parser.add_argument('--output', default='camera_info.yaml')
    parser.add_argument('--camera-name', default='imx708_wide')
    args = parser.parse_args()

    paths = sorted(p for ext in ('png', 'jpg', 'jpeg')
                   for p in glob.glob(os.path.join(args.folder, f'*.{ext}')))
    print(f'{len(paths)} frames in {args.folder}')
    frames, size = detect(paths, make_board(args), args.min_corners)
    if len(frames) < 10:
        sys.exit(f'Only {len(frames)} usable frames; record more (aim for 40 or more)')
    print(f'{len(frames)} usable frames at {size[0]}x{size[1]}, '
          f'{sum(len(f[2]) for f in frames)} corners')
    report_coverage(frames, size, os.path.join(args.folder, 'coverage.png'))

    held_out = frames[::args.holdout_every]
    fitted = [f for i, f in enumerate(frames) if i % args.holdout_every]
    print(f'\nFitted on {len(fitted)} frames, scored on {len(held_out)} held-out frames:')
    print(f'{"model":<10} {"fit RMS":>8} {"held-out RMS":>13} '
          f'{"fx":>8} {"fy":>8} {"cx":>8} {"cy":>8}')
    for model in args.models.split(','):
        try:
            rms, K, D = calibrate(model, fitted, size)
            score = reprojection_rms(model, K, D, held_out)
        except cv2.error as error:
            print(f'{model:<10} failed: {str(error).strip().splitlines()[-1]}')
            continue
        print(f'{model:<10} {rms:8.3f} {score:13.3f} {K[0, 0]:8.1f} {K[1, 1]:8.1f} '
              f'{K[0, 2]:8.1f} {K[1, 2]:8.1f}   {MODELS[model][1]}')
    print('\nPick the model with the lowest held-out RMS (PLAN.md aims for under 0.5 px).')
    print('At 1280x720 in the full-view 2304x1296 sensor mode, expect fx around 520 to 550.')

    if args.write:
        rms, K, D = calibrate(args.write, frames, size)
        print(f'\n{args.write} fitted on all {len(frames)} frames: RMS {rms:.3f} px')
        write_camera_info(args.output, args.write, K, D, size, args.camera_name)


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""
Save camera frames for calibration, one every few seconds.

Run on the Pi while the camera is running (perception.launch.py), and move the
calibration board around the camera's view between saves:

    python3 record_frames.py ~/calibration_frames --interval 1.5 --count 60

Frames are saved as PNG. Raw frames (the default) keep every pixel exact for
corner detection. If raw frames arrive too slowly, add --compressed to record
the camera's JPEG stream instead: about 10 times less data per frame, at the
cost of slight JPEG blur (raise the camera's jpeg_quality to 100 for this).
"""

import argparse
import os
import time

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import CompressedImage, Image


class FrameRecorder(Node):

    def __init__(self, folder, interval, count, topic, compressed):
        super().__init__('calibration_frame_recorder')
        self._folder = folder
        self._interval = interval
        self._count = count
        self._saved = 0
        self._last_save = time.monotonic()  # First frame after one interval
        self._bridge = CvBridge()
        # Reliable, like camera_ros: a best-effort subscriber in another process can lose
        # every frame, because a large image is split into many pieces and losing any
        # piece loses the frame. Depth 1 keeps only the newest frame.
        if compressed:
            topic += '/compressed'
            self.create_subscription(
                CompressedImage, topic, self._on_compressed, QoSProfile(depth=1))
        else:
            self.create_subscription(Image, topic, self._on_image, QoSProfile(depth=1))
        self.get_logger().info(
            f'Saving {count} frames from {topic} to {folder}, one every {interval} s')

    @property
    def done(self):
        return self._saved >= self._count

    def _due(self):
        now = time.monotonic()
        if self.done or now - self._last_save < self._interval:
            return False
        self._last_save = now
        return True

    def _on_image(self, msg):
        if self._due():
            self._save(self._bridge.imgmsg_to_cv2(msg, 'bgr8'))

    def _on_compressed(self, msg):
        if self._due():
            self._save(cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR))

    def _save(self, image):
        path = os.path.join(self._folder, f'frame_{self._saved:03d}.png')
        cv2.imwrite(path, image)
        self._saved += 1
        self.get_logger().info(
            f'Saved {self._saved}/{self._count}: {path} '
            f'({image.shape[1]}x{image.shape[0]}). Move the board')


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('folder', help='where to save the frames')
    parser.add_argument('--interval', type=float, default=1.5, help='seconds between saves')
    parser.add_argument('--count', type=int, default=60, help='frames to save')
    parser.add_argument('--topic', default='/camera/image_raw')
    parser.add_argument('--compressed', action='store_true',
                        help='record the JPEG stream (<topic>/compressed) instead of raw frames')
    args = parser.parse_args()
    os.makedirs(args.folder, exist_ok=True)

    rclpy.init()
    node = FrameRecorder(args.folder, args.interval, args.count, args.topic, args.compressed)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()

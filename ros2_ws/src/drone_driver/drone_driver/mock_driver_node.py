"""Kinematic mock drone + synthetic camera.

Integrates /cmd_vel (body-frame Twist) into an odom pose, publishes /drone/odom,
and renders an ArUco marker at the (optionally moving) target position onto a
synthetic image published on /camera/image_raw with matching /camera/camera_info.
Lets the whole vision -> estimation -> control chain run without hardware.
"""
import math
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import Empty
from std_srvs.srv import Trigger
import cv2
from cv_bridge import CvBridge
from drone_toolkit.frames import R_cam_to_world
from drone_toolkit.ros_conv import make_odom


class MockDriver(Node):
    def __init__(self):
        super().__init__('mock_driver')
        p = self.declare_parameters('', [
            ('rate_hz', 30.0), ('image_width', 960), ('image_height', 720),
            ('fx', 920.0), ('fy', 920.0),
            ('camera_pitch_deg', -90.0),        # -90 = straight down, 0 = forward (Tello)
            ('marker_length_m', 0.15), ('marker_id', 0),
            ('target_xy', [2.0, 0.5]), ('target_vel_xy', [0.0, 0.0]),
            ('start_xyz', [0.0, 0.0, 1.2]), ('latency_frames', 3),
            ('detection_dropout_prob', 0.0),
        ])
        g = lambda n: self.get_parameter(n).value
        self.dt = 1.0 / g('rate_hz')
        self.W, self.H = g('image_width'), g('image_height')
        self.K = np.array([[g('fx'), 0, self.W / 2], [0, g('fy'), self.H / 2], [0, 0, 1]], float)
        self.pitch = math.radians(g('camera_pitch_deg'))
        self.marker_len = g('marker_length_m')
        self.target = np.array([*g('target_xy'), 0.0])
        self.target_vel = np.array([*g('target_vel_xy'), 0.0])
        self.pos = np.array(g('start_xyz'), float)
        self.yaw = 0.0
        self.cmd = np.zeros(4)   # vx vy vz yaw_rate (body)
        self.flying = True
        self.latency = int(g('latency_frames'))
        self.dropout = float(g('detection_dropout_prob'))
        self.queue = []
        self.bridge = CvBridge()
        self.marker_img = cv2.aruco.generateImageMarker(
            cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), int(g('marker_id')), 200)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.pub_odom = self.create_publisher(Odometry, '/drone/odom', 10)
        self.pub_img = self.create_publisher(Image, '/camera/image_raw', 5)
        self.pub_info = self.create_publisher(CameraInfo, '/camera/camera_info', 5)
        self.create_service(Trigger, '/drone/takeoff', lambda rq, rs: self._set_fly(True, rs))
        self.create_service(Trigger, '/drone/land', lambda rq, rs: self._set_fly(False, rs))
        self.create_timer(self.dt, self.tick)
        self.get_logger().info('mock driver up')

    def _set_fly(self, f, rs):
        self.flying = f; rs.success = True; return rs

    def on_cmd(self, m: Twist):
        self.cmd = np.array([m.linear.x, m.linear.y, m.linear.z, m.angular.z])

    def tick(self):
        t = self.get_clock().now()
        if self.flying:
            c, s = math.cos(self.yaw), math.sin(self.yaw)
            vw = np.array([c * self.cmd[0] - s * self.cmd[1], s * self.cmd[0] + c * self.cmd[1], self.cmd[2]])
            self.pos += vw * self.dt
            self.pos[2] = max(self.pos[2], 0.0)
            self.yaw += self.cmd[3] * self.dt
        self.target += self.target_vel * self.dt

        self.pub_odom.publish(make_odom(self.pos, self.yaw, t.to_msg()))

        img = self.render()
        self.queue.append((t.to_msg(), img))
        if len(self.queue) > self.latency:
            stamp, im = self.queue.pop(0)
            if np.random.rand() >= self.dropout:
                msg = self.bridge.cv2_to_imgmsg(im, 'bgr8'); msg.header.stamp = stamp
                msg.header.frame_id = 'camera_optical'
                self.pub_img.publish(msg)
            ci = CameraInfo()
            ci.header.stamp = stamp; ci.header.frame_id = 'camera_optical'
            ci.width, ci.height = self.W, self.H
            ci.k = self.K.flatten().tolist(); ci.d = [0.0] * 5
            ci.distortion_model = 'plumb_bob'
            self.pub_info.publish(ci)

    def world_to_cam(self):
        return R_cam_to_world(self.yaw, math.degrees(self.pitch)).T

    def render(self):
        img = np.full((self.H, self.W, 3), 200, np.uint8)
        R_cw = self.world_to_cam()
        half = self.marker_len / 2
        corners_w = self.target + np.array([[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]])
        pts = []
        for cw in corners_w:
            pc = R_cw @ (cw - self.pos)
            if pc[2] <= 0.05:
                return img
            uv = self.K @ (pc / pc[2])
            pts.append(uv[:2])
        pts = np.array(pts, np.float32)
        src = np.array([[0, 0], [200, 0], [200, 200], [0, 200]], np.float32)
        Hm = cv2.getPerspectiveTransform(src, pts)
        m = cv2.cvtColor(self.marker_img, cv2.COLOR_GRAY2BGR)
        warped = cv2.warpPerspective(m, Hm, (self.W, self.H), borderValue=(0, 0, 0))
        mask = cv2.warpPerspective(np.full((200, 200), 255, np.uint8), Hm, (self.W, self.H))
        img[mask > 0] = warped[mask > 0]
        return img


def main():
    rclpy.init(); n = MockDriver()
    try: rclpy.spin(n)
    finally: n.destroy_node(); rclpy.shutdown()

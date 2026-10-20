"""Thin Tello driver using djitellopy. Same topic contract as the mock driver.

Topics: /cmd_vel (Twist, body frame, m/s and rad/s -> mapped to Tello rc -100..100),
        /drone/odom (dead-reckoned from Tello height + velocity, low quality),
        /camera/image_raw, /camera/camera_info (from config/camera_info.yaml),
        /drone/battery (Float32). Services: /drone/takeoff, /drone/land, /drone/emergency.
Alternative: use the tello_ros package and drop this node; keep the topic names.
"""
import math, time
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import Float32
from std_srvs.srv import Trigger
from cv_bridge import CvBridge


class TelloDriver(Node):
    def __init__(self):
        super().__init__('tello_driver')
        self.declare_parameter('max_speed_mps', 1.0)
        self.declare_parameter('max_yaw_rate_rps', 1.5)
        self.declare_parameter('camera_matrix', [920.0, 0.0, 480.0, 0.0, 920.0, 360.0, 0.0, 0.0, 1.0])
        self.declare_parameter('dist_coeffs', [0.0, 0.0, 0.0, 0.0, 0.0])
        from djitellopy import Tello  # imported here so the package builds without it
        self.tello = Tello(); self.tello.connect(); self.tello.streamon()
        self.get_logger().info(f'Tello battery {self.tello.get_battery()}%')
        self.reader = self.tello.get_frame_read()
        self.bridge = CvBridge()
        self.pos = np.zeros(3); self.yaw = 0.0; self.t_last = time.time()
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.pub_img = self.create_publisher(Image, '/camera/image_raw', 5)
        self.pub_info = self.create_publisher(CameraInfo, '/camera/camera_info', 5)
        self.pub_odom = self.create_publisher(Odometry, '/drone/odom', 10)
        self.pub_bat = self.create_publisher(Float32, '/drone/battery', 1)
        self.create_service(Trigger, '/drone/takeoff', self.srv_takeoff)
        self.create_service(Trigger, '/drone/land', self.srv_land)
        self.create_service(Trigger, '/drone/emergency', self.srv_emergency)
        self.create_timer(1 / 30.0, self.tick)

    def _rc(self, v, vmax): return int(np.clip(100 * v / vmax, -100, 100))

    def on_cmd(self, m: Twist):
        vmax = self.get_parameter('max_speed_mps').value
        wmax = self.get_parameter('max_yaw_rate_rps').value
        # Tello rc: left/right, forward/back, up/down, yaw (positive = clockwise)
        self.tello.send_rc_control(self._rc(-m.linear.y, vmax), self._rc(m.linear.x, vmax),
                                   self._rc(m.linear.z, vmax), self._rc(-m.angular.z, wmax))

    def srv_takeoff(self, rq, rs): self.tello.takeoff(); rs.success = True; return rs
    def srv_land(self, rq, rs): self.tello.land(); rs.success = True; return rs
    def srv_emergency(self, rq, rs): self.tello.emergency(); rs.success = True; return rs

    def tick(self):
        now = self.get_clock().now().to_msg()
        frame = self.reader.frame
        if frame is not None:
            msg = self.bridge.cv2_to_imgmsg(frame[:, :, ::-1].copy(), 'bgr8')
            msg.header.stamp = now; msg.header.frame_id = 'camera_optical'
            self.pub_img.publish(msg)
            ci = CameraInfo(); ci.header = msg.header
            ci.height, ci.width = frame.shape[:2]
            ci.k = list(self.get_parameter('camera_matrix').value)
            ci.d = list(self.get_parameter('dist_coeffs').value); ci.distortion_model = 'plumb_bob'
            self.pub_info.publish(ci)
        # crude dead reckoning from Tello's reported body velocities (dm/s) and yaw
        t = time.time(); dt = t - self.t_last; self.t_last = t
        vx, vy = self.tello.get_speed_x() / 10.0, self.tello.get_speed_y() / 10.0
        self.yaw = math.radians(self.tello.get_yaw())
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.pos[0] += (c * vx - s * vy) * dt; self.pos[1] += (s * vx + c * vy) * dt
        self.pos[2] = self.tello.get_height() / 100.0
        od = Odometry(); od.header.stamp = now; od.header.frame_id = 'odom'; od.child_frame_id = 'base_link'
        od.pose.pose.position.x, od.pose.pose.position.y, od.pose.pose.position.z = map(float, self.pos)
        od.pose.pose.orientation.z = math.sin(self.yaw / 2); od.pose.pose.orientation.w = math.cos(self.yaw / 2)
        self.pub_odom.publish(od)
        self.pub_bat.publish(Float32(data=float(self.tello.get_battery())))


def main():
    rclpy.init(); n = TelloDriver()
    try: rclpy.spin(n)
    finally:
        try: n.tello.send_rc_control(0, 0, 0, 0); n.tello.streamoff()
        except Exception: pass
        n.destroy_node(); rclpy.shutdown()

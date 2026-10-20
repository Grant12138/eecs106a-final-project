"""estimator_node: fuses /target/detection (camera frame) with /drone/odom into a
fixed-frame target estimate on /target/state. Uses TF for camera->odom if available,
otherwise the static `camera_pitch_deg` parameter (matches the mock driver)."""
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from drone_msgs.msg import TargetDetection, TargetState
from drone_toolkit.frames import R_cam_to_world
from drone_toolkit.ros_conv import odom_pose_yaw
from .kalman import TargetKF


class EstimatorNode(Node):
    def __init__(self):
        super().__init__('estimator_node')
        self.declare_parameter('camera_pitch_deg', -90.0)
        self.declare_parameter('accel_std', 0.5)
        self.declare_parameter('publish_rate_hz', 30.0)
        self.kf = TargetKF(self.get_parameter('accel_std').value)
        self.odom = None
        self.t_prev = None
        self.create_subscription(Odometry, '/drone/odom', self.on_odom, 10)
        self.create_subscription(TargetDetection, '/target/detection', self.on_det, 10)
        self.pub = self.create_publisher(TargetState, '/target/state', 10)
        self.create_timer(1.0 / self.get_parameter('publish_rate_hz').value, self.tick)

    def on_odom(self, m): self.odom = m

    def now_s(self): return self.get_clock().now().nanoseconds * 1e-9

    def on_det(self, d: TargetDetection):
        if self.odom is None:
            return
        drone_pos, yaw = odom_pose_yaw(self.odom)
        R = R_cam_to_world(yaw, self.get_parameter('camera_pitch_deg').value)
        z_cam = np.array([d.pose.position.x, d.pose.position.y, d.pose.position.z])
        z_w = drone_pos + R @ z_cam
        R_cov = R @ np.array(d.covariance).reshape(6, 6)[:3, :3] @ R.T
        self._predict_to_now()
        self.kf.update(z_w, R_cov, self.now_s())
        self._detected_this_tick = True

    def _predict_to_now(self):
        t = self.now_s()
        if self.t_prev is not None:
            self.kf.predict(t - self.t_prev)
        self.t_prev = t

    _detected_this_tick = False

    def tick(self):
        self._predict_to_now()
        if not self.kf.initialised:
            return
        m = TargetState(); m.header.stamp = self.get_clock().now().to_msg(); m.header.frame_id = 'odom'
        m.position.x, m.position.y, m.position.z = map(float, self.kf.position)
        m.velocity.x, m.velocity.y, m.velocity.z = map(float, self.kf.velocity)
        m.covariance = self.kf.P.flatten().tolist()
        m.detected = self._detected_this_tick
        m.time_since_detection = float(self.now_s() - (self.kf.t_last_meas or 0.0))
        self._detected_this_tick = False
        self.pub.publish(m)


def main():
    rclpy.init(); n = EstimatorNode()
    try: rclpy.spin(n)
    finally: n.destroy_node(); rclpy.shutdown()

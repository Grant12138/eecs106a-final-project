"""target_estimator: TargetDetection + PX4 attitude/position -> TargetEstimate in local NED.

For each detection: look up attitude and position at the exposure time,
undistort the pixel, intersect the ray with the ground plane D = D_ground,
and feed the ground point to TargetFilter. See docs/PLAN.md, Estimation.
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from landing_interfaces.msg import TargetDetection, TargetEstimate
from px4_msgs.msg import VehicleAttitude, VehicleLandDetected, VehicleLocalPosition

from landing_perception.camera_model import CameraModel
from landing_perception.geometry import (
    R_BC_NOSE_UP, camera_pose, ground_error_std, intersect_ground, quat_to_rot)
from landing_perception.pose_history import PoseHistory
from landing_perception.target_filter import FilterParams, TargetFilter


def px4_topic(base, msg_type):
    """PX4 publishes versioned messages (MESSAGE_VERSION > 0) on '<topic>_v<N>'."""
    version = getattr(msg_type, 'MESSAGE_VERSION', 0)
    return f'{base}_v{version}' if version else base


class TargetEstimatorNode(Node):
    def __init__(self):
        super().__init__('target_estimator')
        p = self.declare_parameter
        calib = p('camera_calibration', '').value
        self.R_bc = np.array(p('R_bc', R_BC_NOSE_UP.ravel().tolist()).value, float).reshape(3, 3)
        self.t_bc = np.array(p('t_bc', [0.0, 0.0, 0.0]).value, float)
        # Height of the vehicle origin (PX4 local position) above the ground when landed
        self.origin_height = p('origin_height_above_ground', 0.0).value
        self.angle_std = math.radians(p('angle_std_deg', 1.0).value)
        self.height_std = p('height_std', 0.5).value
        self.max_rate = math.radians(p('max_angular_rate_dps', 60.0).value)
        self.min_ray_down = p('min_ray_down', 0.1).value
        self.filter = TargetFilter(FilterParams(
            gate_sigma=p('gate_sigma', 3.0).value,
            n_valid=p('n_valid', 5).value,
            reset_after=p('reset_after', 5).value,
            process_noise=p('process_noise', 0.01).value,
        ))
        topic_att = px4_topic(p('topic_attitude', '/fmu/out/vehicle_attitude').value, VehicleAttitude)
        topic_pos = px4_topic(
            p('topic_local_position', '/fmu/out/vehicle_local_position').value, VehicleLocalPosition)
        topic_land = px4_topic(
            p('topic_land_detected', '/fmu/out/vehicle_land_detected').value, VehicleLandDetected)

        if not calib:
            raise RuntimeError('parameter camera_calibration (path to camera_info YAML) is required')
        self.camera = CameraModel.from_yaml(calib)
        self.get_logger().info(
            f'camera {self.camera.width}x{self.camera.height} {self.camera.model}, '
            f'f={self.camera.focal_px:.1f}px')

        self.history = PoseHistory()
        # D_ground is only learned while PX4 says we are landed, so a node restarted
        # in the air never mistakes the current altitude for the ground.
        self.landed = False
        self.d_ground = None
        self.drops = {}

        self.create_subscription(VehicleAttitude, topic_att, self.on_attitude, qos_profile_sensor_data)
        self.create_subscription(VehicleLocalPosition, topic_pos, self.on_position, qos_profile_sensor_data)
        self.create_subscription(VehicleLandDetected, topic_land, self.on_land, qos_profile_sensor_data)
        self.create_subscription(TargetDetection, 'target_detection', self.on_detection, 10)
        self.pub = self.create_publisher(TargetEstimate, 'target_estimate', 10)
        self.create_timer(1.0 / p('publish_rate', 10.0).value, self.publish)
        self.create_timer(5.0, self.log_drops)

    def on_attitude(self, msg):
        self.history.attitude.add(msg.timestamp_sample, msg.q)

    def on_position(self, msg):
        if not (msg.xy_valid and msg.z_valid):
            return
        self.history.position.add(msg.timestamp_sample, [msg.x, msg.y, msg.z])
        if self.landed:
            # Down is positive, so the ground is origin_height below the landed origin
            self.d_ground = msg.z + self.origin_height

    def on_land(self, msg):
        if self.landed and not msg.landed and self.d_ground is not None:
            self.get_logger().info(f'took off, D_ground = {self.d_ground:.2f} m')
        self.landed = msg.landed

    def drop(self, reason):
        self.drops[reason] = self.drops.get(reason, 0) + 1

    def log_drops(self):
        if self.drops:
            self.get_logger().info(f'dropped detections: {self.drops}')
            self.drops = {}

    def on_detection(self, msg):
        t = msg.timestamp_sample
        if self.d_ground is None:
            return self.drop('no D_ground yet')
        pose = self.history.at(t)
        if pose is None:
            return self.drop('no pose at exposure time')
        rate = self.history.angular_rate(t)
        if rate is not None and rate > self.max_rate:
            return self.drop('angular rate too high')
        q, p_n = pose

        R_nc, c_n = camera_pose(quat_to_rot(q), p_n, self.R_bc, self.t_bc)
        ray_c = self.camera.pixel_to_ray(msg.u, msg.v)
        if ray_c is None:
            return self.drop('undistortion failed')
        g = intersect_ground(ray_c, R_nc, c_n, self.d_ground, self.min_ray_down)
        if g is None:
            return self.drop('ray misses ground')

        height = self.d_ground - c_n[2]
        dist = float(np.hypot(g[0] - c_n[0], g[1] - c_n[1]))
        angle_std = math.hypot(self.angle_std, msg.pixel_std / self.camera.focal_px)
        sigma = ground_error_std(height, dist, angle_std, self.height_std)
        if not self.filter.update(g[:2], sigma, t):
            self.drop('gated')
        self.publish()

    def publish(self):
        f = self.filter
        msg = TargetEstimate()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'local_ned'
        msg.valid = f.valid
        if f.x is not None:
            msg.timestamp_last_update = int(f.t_us)
            msg.north, msg.east = float(f.x[0]), float(f.x[1])
            msg.std = float(f.std)
        if self.d_ground is not None:
            msg.down = float(self.d_ground)
        msg.n_accepted = f.n_accepted
        msg.n_rejected = f.n_rejected
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = TargetEstimatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

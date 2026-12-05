"""ROS node: target detections plus PX4 pose in, filtered target position out."""

import math
from typing import Optional

from builtin_interfaces.msg import Time
from estimation.axis import AxisTracker
from estimation.clock_offset import ClockOffset
from estimation.geometry import (
    CAMERA_TOP_TOWARD_NOSE,
    ground_sigma,
    GroundPoint,
    locate_dot,
    locate_on_ground,
    rotation_from_quaternion,
)
from estimation.ground import DotGround, GroundTracker
from estimation.pose_history import PoseHistory
from estimation.target_filter import TargetFilter
from interfaces.msg import TargetDetection, TargetEstimate
import numpy as np
from px4_msgs.msg import VehicleAttitude, VehicleLandDetected, VehicleLocalPosition
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


def stamp_to_seconds(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


class TargetEstimator(Node):
    """
    Place each detection on the ground and filter the results.

    For every TargetDetection, the drone's attitude and position at the
    frame's capture time are interpolated from PX4's messages, the ray is
    intersected with the ground (D_ground, recorded while landed, then measured
    from the target's center dot once it's close), and the result goes into a
    TargetFilter. A TargetEstimate is published for every
    TargetDetection, detected or not, so the mission sees a steady stream.
    """

    def __init__(self):
        super().__init__('target_estimator')

        # Camera mount, measured from the point PX4 reports (see geometry.py)
        self._R_bc = np.array(
            self.declare_parameter(
                'camera_rotation', CAMERA_TOP_TOWARD_NOSE.flatten().tolist()).value,
            dtype=float).reshape(3, 3)
        if (not np.allclose(self._R_bc @ self._R_bc.T, np.eye(3), atol=1e-3)
                or np.linalg.det(self._R_bc) < 0.0):
            raise ValueError('camera_rotation must be a rotation matrix (row-major, 9 values)')
        self._t_bc = np.array(
            self.declare_parameter('camera_offset', [0.0, 0.0, 0.0]).value, dtype=float)
        reference_height = self.declare_parameter('reference_height', 0.0).value

        # Real radius of the target's center dot (m); 0 to not measure height from it. For
        # the pickup box: sqrt(length x width) / 2 of its top (see TargetDetection.dot_radius).
        self._dot_radius = self.declare_parameter('dot_radius', 0.145).value
        # What dot_radius measures, for log messages
        self._dot_name = self.declare_parameter('dot_name', 'center dot').value
        # Farther than this the dot is too few pixels wide to measure well (m)
        self._max_dot_depth = self.declare_parameter('max_dot_depth', 4.0).value
        # Ignore dot sightings this far from the pad's ground height (m)
        self._max_ground_difference = self.declare_parameter('max_ground_difference', 2.0).value

        # Error model and gating
        self._angle_sigma = math.radians(self.declare_parameter('angle_sigma_deg', 1.0).value)
        self._min_sigma = self.declare_parameter('min_sigma', 0.05).value
        self._max_off_vertical = math.radians(
            self.declare_parameter('max_off_vertical_deg', 70.0).value)
        self._max_angular_rate = math.radians(
            self.declare_parameter('max_angular_rate_deg', 30.0).value)

        self._filter = TargetFilter(
            process_noise=self.declare_parameter('process_noise', 0.01).value,
            gate_sigma=self.declare_parameter('gate_sigma', 3.0).value,
            min_detections=self.declare_parameter('min_detections', 5).value,
            max_rejections=self.declare_parameter('max_rejections', 10).value)

        self._clock_offset = ClockOffset()
        self._history = PoseHistory()
        self._ground = GroundTracker(reference_height)
        self._dot_ground = DotGround()
        self._axis = AxisTracker()
        self._xy_reset_counter: Optional[int] = None
        self._z_reset_counter: Optional[int] = None
        self._quat_reset_counter: Optional[int] = None
        self._last_detection = Time()
        self._was_valid = False

        self._estimate_pub = self.create_publisher(TargetEstimate, 'target_estimate', 10)
        self.create_subscription(
            TargetDetection, 'target_detection', self._on_detection, 10)
        # PX4 publishes best effort, so these subscriptions must be best effort too
        self.create_subscription(
            VehicleAttitude, '/fmu/out/vehicle_attitude', self._on_attitude,
            qos_profile_sensor_data)
        self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
            self._on_local_position, qos_profile_sensor_data)
        self.create_subscription(
            VehicleLandDetected, '/fmu/out/vehicle_land_detected', self._on_land_detected,
            qos_profile_sensor_data)

        self.get_logger().info(
            f'Camera offset {self._t_bc.tolist()} m, reference point {reference_height} m '
            'above the ground when landed')

    # PX4 messages

    def _px4_sample_time(self, timestamp: int, timestamp_sample: int) -> Optional[float]:
        """Convert a PX4 message's sample time to ROS time (s)."""
        now = self.get_clock().now().nanoseconds * 1e-9
        first = self._clock_offset.offset is None
        self._clock_offset.add(timestamp * 1e-6, now)
        if first:
            self.get_logger().info(
                f'PX4 clock offset: ROS time = PX4 time + {self._clock_offset.offset:.3f} s')
        return self._clock_offset.to_ros((timestamp_sample or timestamp) * 1e-6)

    def _on_attitude(self, msg: VehicleAttitude) -> None:
        if (self._quat_reset_counter is not None
                and msg.quat_reset_counter != self._quat_reset_counter):
            self._history.clear_attitudes()
        self._quat_reset_counter = msg.quat_reset_counter
        time = self._px4_sample_time(msg.timestamp, msg.timestamp_sample)
        self._history.add_attitude(time, msg.q)

    def _on_local_position(self, msg: VehicleLocalPosition) -> None:
        if self._xy_reset_counter is not None and msg.xy_reset_counter != self._xy_reset_counter:
            delta_north, delta_east = float(msg.delta_xy[0]), float(msg.delta_xy[1])
            self._history.shift_positions([delta_north, delta_east, 0.0])
            self._filter.shift(delta_north, delta_east)
            self.get_logger().info(
                f'PX4 position reset by ({delta_north:.2f}, {delta_east:.2f}) m; estimate moved')
        if self._z_reset_counter is not None and msg.z_reset_counter != self._z_reset_counter:
            delta_down = float(msg.delta_z)
            self._history.shift_positions([0.0, 0.0, delta_down])
            self._ground.shift(delta_down)
            self._dot_ground.shift(delta_down)
            self.get_logger().info(f'PX4 height reset by {delta_down:.2f} m; ground moved')
        self._xy_reset_counter = msg.xy_reset_counter
        self._z_reset_counter = msg.z_reset_counter

        time = self._px4_sample_time(msg.timestamp, msg.timestamp_sample)
        if not (msg.xy_valid and msg.z_valid):
            return
        self._history.add_position(time, [msg.x, msg.y, msg.z])
        self._ground.add_position(time, msg.z)

    def _on_land_detected(self, msg: VehicleLandDetected) -> None:
        if msg.landed != self._ground.landed:
            if msg.landed:
                self.get_logger().info('Landed: recording the ground height')
                self._dot_ground.reset()
            else:
                self.get_logger().info(
                    f'Took off: ground fixed at Down = {self._ground.ground_down}')
        self._ground.set_landed(msg.landed)

    # Detections

    def _on_detection(self, msg: TargetDetection) -> None:
        if msg.detected:
            self._add_sighting(msg)
        self._publish(msg.header.stamp)

    def _add_sighting(self, msg: TargetDetection) -> None:
        ground_down = self._ground.ground_down
        if ground_down is None:
            self.get_logger().warn(
                "Ground height unknown: PX4 hasn't reported the drone landed yet",
                throttle_duration_sec=5.0)
            return

        time = stamp_to_seconds(msg.header.stamp)
        q = self._history.attitude_at(time)
        position = self._history.position_at(time)
        if q is None or position is None:
            self.get_logger().warn(
                "No PX4 attitude or position at the frame's capture time",
                throttle_duration_sec=5.0)
            return

        # While turning fast, a small timing error becomes a large angle error
        rate = self._history.angular_rate_at(time)
        if rate is not None and rate > self._max_angular_rate:
            return

        R_nb = rotation_from_quaternion(q)
        self._measure_ground(msg, R_nb, position, ground_down)
        if self._dot_ground.ground_down is not None:
            ground_down = self._dot_ground.ground_down

        # The detected point can sit above the ground, like the top of the pickup box
        plane_down = ground_down - msg.height_above_ground
        point = locate_on_ground(
            msg.ray_x, msg.ray_y, R_nb, position,
            self._R_bc, self._t_bc, plane_down, self._max_off_vertical)
        if point is None:
            return

        detections_before = self._filter.num_detections
        sigma = ground_sigma(point, self._angle_sigma, self._min_sigma)
        if not self._filter.update(time, point.north, point.east, sigma):
            return
        self._last_detection = msg.header.stamp
        if msg.has_axis:
            self._add_axis(msg, R_nb, position, plane_down, point)
        if detections_before > 0 and self._filter.num_detections == 1:
            self.get_logger().warn(
                'Sightings kept disagreeing with the estimate: restarted it at '
                f'({point.north:.2f}, {point.east:.2f})')
        if self._filter.valid and not self._was_valid:
            self.get_logger().info(
                f'Estimate valid: ({self._filter.north:.2f}, {self._filter.east:.2f}) '
                f'+- {self._filter.std_dev:.2f} m')
        self._was_valid = self._filter.valid

    def _add_axis(
        self, msg: TargetDetection, R_nb: np.ndarray, position: np.ndarray, plane_down: float,
        point: GroundPoint
    ) -> None:
        """Turn the box's long side into a heading by placing its end on its middle's plane."""
        end = locate_on_ground(
            msg.axis_ray_x, msg.axis_ray_y, R_nb, position,
            self._R_bc, self._t_bc, plane_down, self._max_off_vertical)
        if end is None or (end.north, end.east) == (point.north, point.east):
            return
        first = self._axis.yaw is None
        self._axis.add(math.atan2(end.east - point.east, end.north - point.north))
        if first and self._axis.yaw is not None:
            self.get_logger().info(
                f'The {self._dot_name} points {math.degrees(self._axis.yaw) % 180.0:.0f} deg '
                'from north (or the opposite way)')

    def _measure_ground(
        self, msg: TargetDetection, R_nb: np.ndarray, position: np.ndarray, pad_ground_down: float
    ) -> None:
        """Measure the ground height at the target from how big the center dot looks."""
        if msg.dot_radius <= 0.0 or self._dot_radius <= 0.0:
            return
        depth = self._dot_radius / msg.dot_radius
        if depth > self._max_dot_depth:
            return
        down = float(locate_dot(
            msg.ray_x, msg.ray_y, depth, R_nb, position, self._R_bc, self._t_bc)[2])
        down += msg.height_above_ground  # From the measured point down to the ground
        difference = down - pad_ground_down
        if abs(difference) > self._max_ground_difference:
            self.get_logger().warn(
                f'{self._dot_name.capitalize()} puts the ground {difference:+.1f} m below the '
                'pad: ignoring it',
                throttle_duration_sec=5.0)
            return
        first = self._dot_ground.ground_down is None
        self._dot_ground.add(down)
        if first and self._dot_ground.ground_down is not None:
            self.get_logger().info(
                f'Measuring height from the {self._dot_name}: ground is {difference:+.2f} m '
                "below the pad by PX4's height")

    def _publish(self, stamp) -> None:
        estimate = TargetEstimate()
        estimate.header.stamp = stamp
        estimate.header.frame_id = 'px4_local_ned'
        estimate.valid = self._filter.valid
        estimate.north = self._filter.north
        estimate.east = self._filter.east
        dot_ground_down = self._dot_ground.ground_down
        ground_down = self._ground.ground_down if dot_ground_down is None else dot_ground_down
        estimate.down = ground_down if ground_down is not None else math.nan
        estimate.landed_down = math.nan
        if dot_ground_down is not None:
            estimate.landed_down = dot_ground_down - self._ground.reference_height
        estimate.std_dev = self._filter.std_dev if self._filter.has_estimate else math.nan
        box_yaw = self._axis.yaw
        estimate.box_yaw = box_yaw if box_yaw is not None else math.nan
        estimate.num_detections = self._filter.num_detections
        estimate.last_detection = self._last_detection
        self._estimate_pub.publish(estimate)


def main(args=None):
    rclpy.init(args=args)
    node = TargetEstimator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

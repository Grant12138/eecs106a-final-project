"""ROS node: run the mission state machine against PX4 over uXRCE-DDS."""

import dataclasses
import math

from interfaces.msg import TargetDetection, TargetEstimate
from mission.state_machine import (
    Command,
    GRIPPER_CLOSED,
    GRIPPER_OPEN,
    Mission,
    MissionConfig,
    PickupSighting,
    TargetInfo,
    VehicleState,
)
import numpy as np
from px4_msgs.msg import (
    OffboardControlMode,
    SensorGps,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLocalPosition,
    VehicleStatus,
)
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger

# PX4's main mode number for offboard (px4_custom_mode.h), used with DO_SET_MODE
PX4_CUSTOM_MAIN_MODE_OFFBOARD = 6.0
# MAV_MODE_FLAG_CUSTOM_MODE_ENABLED: DO_SET_MODE's param2 is a PX4 mode
MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1.0

# PX4 messages older than this count as missing (s)
PX4_DATA_TIMEOUT = 1.0


def stamp_to_seconds(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


class MissionNode(Node):
    """
    Feed PX4's state into Mission at a fixed rate and send back its output.

    The mission starts when the pilot arms the drone. Service: ~/abort
    (std_srvs/Trigger). Publishes the current state on ~/state.

    Given pickup_lat and pickup_lon, it also follows pickup_estimate and
    pickup_detection. With a pickup, or release_after_landing, it calls the
    gripper node's /gripper/grip and /gripper/release services (std_srvs/Trigger).
    """

    def __init__(self):
        super().__init__('mission')
        target_lat = self._param('target_lat', math.nan)
        target_lon = self._param('target_lon', math.nan)
        if not (math.isfinite(target_lat) and math.isfinite(target_lon)):
            raise ValueError('Set the target_lat and target_lon parameters (degrees)')
        pickup_lat = self._param('pickup_lat', math.nan)
        pickup_lon = self._param('pickup_lon', math.nan)
        if math.isfinite(pickup_lat) != math.isfinite(pickup_lon):
            raise ValueError('Set both pickup_lat and pickup_lon, or neither')
        has_pickup = math.isfinite(pickup_lat)
        defaults = MissionConfig()
        config = MissionConfig(**{
            f.name: self._param(f.name, getattr(defaults, f.name))
            for f in dataclasses.fields(MissionConfig)})
        rate = self._param('rate', 20.0)
        self._system_id = self._param('px4_system_id', 1)
        self._mission = Mission(
            config, target_lat, target_lon,
            pickup_lat if has_pickup else None, pickup_lon if has_pickup else None)

        self._status = None
        self._status_time = -math.inf
        self._local_position = None
        self._local_position_time = -math.inf
        self._gps_fix_type = 0
        self._target = None
        self._pickup_target = None
        self._pickup_sighting = None
        self._gripper = None        # Last position the gripper node confirmed
        self._gripper_call = None   # The service call in flight, if any
        self._last_state = None
        self._last_leg = None

        self._offboard_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', 10)
        self._setpoint_pub = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', 10)
        self._command_pub = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', 10)
        # Latched, so a monitor that starts late still sees the current state
        self._state_pub = self.create_publisher(
            String, '~/state', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # Latched too: each detector only runs during its own leg, so the pickup and bullseye
        # detectors don't both take CPU (perception's target_detector and pickup_detector)
        self._leg_pub = self.create_publisher(
            String, '~/leg', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        # PX4 publishes best effort, so these subscriptions must be best effort too
        self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status_v1', self._on_status, qos_profile_sensor_data)
        self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
            self._on_local_position, qos_profile_sensor_data)
        self.create_subscription(
            SensorGps, '/fmu/out/vehicle_gps_position', self._on_gps, qos_profile_sensor_data)
        self.create_subscription(TargetEstimate, 'target_estimate', self._on_target, 10)
        if has_pickup:
            self.create_subscription(
                TargetEstimate, 'pickup_estimate', self._on_pickup_target, 10)
            self.create_subscription(
                TargetDetection, 'pickup_detection', self._on_pickup_detection, 10)
        if has_pickup or config.release_after_landing:
            self._grip_client = self.create_client(Trigger, '/gripper/grip')
            self._release_client = self.create_client(Trigger, '/gripper/release')

        self.create_service(Trigger, '~/abort', self._on_abort)
        self.create_timer(1.0 / rate, self._tick)

        self.get_logger().info(
            f'Target coordinate {target_lat:.7f}, {target_lon:.7f}; ending: {config.end}; '
            f'cruise {config.cruise_height} m. Takes off {config.takeoff_delay:g} s after the '
            'pilot arms.')
        if config.end == 'land' and (config.release_after_landing or config.return_after_landing):
            then = []
            if config.release_after_landing:
                then.append('opens the claw')
            if config.return_after_landing:
                then.append('arms again, flies back to where the pilot armed, and lands there')
            self.get_logger().info(
                f'After landing on the target, it {" then ".join(then)}. Stay clear of it.')
        forward, right = config.gripper_offset
        if has_pickup:
            self.get_logger().info(
                f'Pickup first, at {pickup_lat:.7f}, {pickup_lon:.7f}; pickup ending: '
                f'{config.pickup_end}; search height {config.pickup_height} m; claw '
                f'{forward:+.3f} m forward, {right:+.3f} m right of the reference point.')
        elif forward or right:
            self.get_logger().info(
                f'The claw, {forward:+.3f} m forward, {right:+.3f} m right of the reference '
                'point, is what lands on the center of the target.')

    def _param(self, name, default):
        """Declare a parameter that accepts ints for floats (e.g. 12 for 12.0)."""
        if isinstance(default, tuple):
            value = self.declare_parameter(
                name, [float(x) for x in default], ParameterDescriptor(dynamic_typing=True)).value
            return tuple(float(x) for x in value)
        value = self.declare_parameter(
            name, default, ParameterDescriptor(dynamic_typing=True)).value
        return type(default)(value)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # Inputs

    def _on_status(self, msg: VehicleStatus) -> None:
        self._status = msg
        self._status_time = self._now()

    def _on_local_position(self, msg: VehicleLocalPosition) -> None:
        self._local_position = msg
        self._local_position_time = self._now()

    def _on_gps(self, msg: SensorGps) -> None:
        self._gps_fix_type = msg.fix_type

    def _on_target(self, msg: TargetEstimate) -> None:
        self._target = self._target_info(msg)

    def _on_pickup_target(self, msg: TargetEstimate) -> None:
        self._pickup_target = self._target_info(msg)

    def _target_info(self, msg: TargetEstimate) -> TargetInfo:
        return TargetInfo(
            valid=msg.valid, north=msg.north, east=msg.east,
            last_detection=stamp_to_seconds(msg.last_detection), received=self._now(),
            landed_down=msg.landed_down if math.isfinite(msg.landed_down) else None,
            box_yaw=msg.box_yaw if math.isfinite(msg.box_yaw) else None)

    def _on_pickup_detection(self, msg: TargetDetection) -> None:
        if msg.detected:
            # The detector reports the box's top, above the ground, when the box is there
            self._pickup_sighting = PickupSighting(
                time=stamp_to_seconds(msg.header.stamp), box=msg.height_above_ground > 0.0)

    def _vehicle_state(self, now: float) -> VehicleState:
        lpos = self._local_position
        lpos_fresh = lpos is not None and now - self._local_position_time < PX4_DATA_TIMEOUT
        position = None
        if lpos_fresh and lpos.xy_valid and lpos.z_valid:
            position = np.array([lpos.x, lpos.y, lpos.z], dtype=float)
        ref = (lpos.ref_lat, lpos.ref_lon) if lpos_fresh and lpos.xy_global else None
        status = self._status
        status_fresh = status is not None and now - self._status_time < PX4_DATA_TIMEOUT
        return VehicleState(
            time=now,
            position=position,
            heading=float(lpos.heading) if lpos is not None else 0.0,
            armed=(status.arming_state == VehicleStatus.ARMING_STATE_ARMED
                   if status_fresh else None),
            nav_state=status.nav_state if status_fresh else 0,
            failsafe=status_fresh and status.failsafe,
            ref_latlon=ref,
            gps_fix_type=self._gps_fix_type,
            target=self._target,
            disarm_reason=status.latest_disarming_reason if status_fresh else None,
            pickup_target=self._pickup_target,
            pickup_sighting=self._pickup_sighting,
            gripper=self._gripper)

    # Services

    def _on_abort(self, request, response):
        response.success, response.message = self._mission.request_abort()
        self.get_logger().warn(f'Abort: {response.message}')
        return response

    # Control tick

    def _tick(self) -> None:
        now = self._now()
        output = self._mission.step(self._vehicle_state(now))
        for message in self._mission.messages:
            self.get_logger().info(message)
        self._mission.messages.clear()

        if self._mission.state != self._last_state:
            self._last_state = self._mission.state
            self._state_pub.publish(String(data=self._mission.state.value))
        if self._mission.leg != self._last_leg:
            self._last_leg = self._mission.leg
            self._leg_pub.publish(String(data=self._mission.leg))

        timestamp = int(now * 1e6)
        if output.setpoint is not None:
            self._offboard_pub.publish(OffboardControlMode(timestamp=timestamp, position=True))
            setpoint = TrajectorySetpoint(timestamp=timestamp)
            setpoint.position = output.setpoint.position.astype(np.float32).tolist()
            setpoint.velocity = output.setpoint.velocity.astype(np.float32).tolist()
            # NaN tells PX4 not to control these
            setpoint.acceleration = [math.nan] * 3
            setpoint.jerk = [math.nan] * 3
            setpoint.yaw = float(output.setpoint.yaw)
            setpoint.yawspeed = math.nan
            self._setpoint_pub.publish(setpoint)
        for command in output.commands:
            self._send_command(command, timestamp)

    def _send_command(self, command: Command, timestamp: int) -> None:
        if command in (Command.GRIP, Command.RELEASE):
            self._call_gripper(command)
            return
        msg = VehicleCommand(timestamp=timestamp)
        if command == Command.OFFBOARD:
            msg.command = VehicleCommand.VEHICLE_CMD_DO_SET_MODE
            msg.param1 = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
            msg.param2 = PX4_CUSTOM_MAIN_MODE_OFFBOARD
        elif command == Command.LAND:
            msg.command = VehicleCommand.VEHICLE_CMD_NAV_LAND
        elif command == Command.RTL:
            msg.command = VehicleCommand.VEHICLE_CMD_NAV_RETURN_TO_LAUNCH
        elif command == Command.ARM:
            msg.command = VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
            msg.param1 = 1.0
        msg.target_system = self._system_id
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self._command_pub.publish(msg)
        self.get_logger().info(f'Sent {command.value} command to PX4')

    # Gripper

    def _call_gripper(self, command: Command) -> None:
        """Ask the gripper node to close or open the claw; the mission resends if needed."""
        client = self._grip_client if command == Command.GRIP else self._release_client
        if self._gripper_call is not None and not self._gripper_call.done():
            return
        if not client.service_is_ready():
            self.get_logger().warn(
                f'Gripper service {client.srv_name} not available: is the gripper node running?',
                throttle_duration_sec=5.0)
            return
        self.get_logger().info(f'Asking the gripper to {command.value}')
        self._gripper_call = client.call_async(Trigger.Request())
        position = GRIPPER_CLOSED if command == Command.GRIP else GRIPPER_OPEN
        self._gripper_call.add_done_callback(
            lambda future: self._on_gripper_done(future, position))

    def _on_gripper_done(self, future, position: str) -> None:
        response = future.result()
        if response is not None and response.success:
            self._gripper = position
            self.get_logger().info(f'Gripper: {response.message}')
        else:
            self._gripper = None
            message = response.message if response is not None else 'no response'
            self.get_logger().error(f'Gripper failed: {message}')


def main(args=None):
    rclpy.init(args=args)
    node = MissionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

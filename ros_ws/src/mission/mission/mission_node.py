"""ROS node: run the mission state machine against PX4 over uXRCE-DDS."""

import dataclasses
import math

from interfaces.msg import TargetEstimate
from mission.state_machine import Command, Mission, MissionConfig, TargetInfo, VehicleState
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
    """

    def __init__(self):
        super().__init__('mission')
        target_lat = self._param('target_lat', math.nan)
        target_lon = self._param('target_lon', math.nan)
        if not (math.isfinite(target_lat) and math.isfinite(target_lon)):
            raise ValueError('Set the target_lat and target_lon parameters (degrees)')
        defaults = MissionConfig()
        config = MissionConfig(**{
            f.name: self._param(f.name, getattr(defaults, f.name))
            for f in dataclasses.fields(MissionConfig)})
        rate = self._param('rate', 20.0)
        self._system_id = self._param('px4_system_id', 1)
        self._mission = Mission(config, target_lat, target_lon)

        self._status = None
        self._status_time = -math.inf
        self._local_position = None
        self._local_position_time = -math.inf
        self._gps_fix_type = 0
        self._target = None
        self._last_state = None

        self._offboard_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', 10)
        self._setpoint_pub = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', 10)
        self._command_pub = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', 10)
        # Latched, so a monitor that starts late still sees the current state
        self._state_pub = self.create_publisher(
            String, '~/state', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        # PX4 publishes best effort, so these subscriptions must be best effort too
        self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status_v1', self._on_status, qos_profile_sensor_data)
        self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
            self._on_local_position, qos_profile_sensor_data)
        self.create_subscription(
            SensorGps, '/fmu/out/vehicle_gps_position', self._on_gps, qos_profile_sensor_data)
        self.create_subscription(TargetEstimate, 'target_estimate', self._on_target, 10)

        self.create_service(Trigger, '~/abort', self._on_abort)
        self.create_timer(1.0 / rate, self._tick)

        self.get_logger().info(
            f'Target coordinate {target_lat:.7f}, {target_lon:.7f}; ending: {config.end}; '
            f'cruise {config.cruise_height} m. Takes off {config.takeoff_delay:g} s after the '
            'pilot arms.')

    def _param(self, name, default):
        """Declare a parameter that accepts ints for floats (e.g. 12 for 12.0)."""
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
        self._target = TargetInfo(
            valid=msg.valid, north=msg.north, east=msg.east,
            last_detection=stamp_to_seconds(msg.last_detection), received=self._now(),
            landed_down=msg.landed_down if math.isfinite(msg.landed_down) else None)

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
            target=self._target)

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
        msg = VehicleCommand(timestamp=timestamp)
        if command == Command.OFFBOARD:
            msg.command = VehicleCommand.VEHICLE_CMD_DO_SET_MODE
            msg.param1 = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
            msg.param2 = PX4_CUSTOM_MAIN_MODE_OFFBOARD
        elif command == Command.LAND:
            msg.command = VehicleCommand.VEHICLE_CMD_NAV_LAND
        elif command == Command.RTL:
            msg.command = VehicleCommand.VEHICLE_CMD_NAV_RETURN_TO_LAUNCH
        msg.target_system = self._system_id
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self._command_pub.publish(msg)
        self.get_logger().info(f'Sent {command.value} command to PX4')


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

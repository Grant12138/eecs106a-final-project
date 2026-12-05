"""ROS node: open and close the claw through its Pico over USB serial."""

import math
import time
from typing import Optional, Tuple

from gripper.protocol import ClawLink
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger


class GripperNode(Node):
    """
    Services ~/grip and ~/release (std_srvs/Trigger) answer once the claw has moved.

    The Pico takes a servo setting z (see protocol.py); open_z and grip_z are the
    settings for the claw open and closed on the box. Publishes the claw's last
    confirmed position ('open' or 'closed') on ~/state. The serial port is (re)opened
    as needed, so the Pico can be plugged in after the node starts.
    """

    def __init__(self):
        super().__init__('gripper')
        self._port = self.declare_parameter('port', '/dev/ttyACM0').value
        self._timeout = self._float('timeout', 1.0)          # For the Pico's answer (s)
        self._travel_time = self._float('travel_time', 1.0)  # For the servo to move (s)
        self._open_z = self._float('open_z', math.nan)
        self._grip_z = self._float('grip_z', math.nan)
        if not (math.isfinite(self._open_z) and math.isfinite(self._grip_z)):
            raise ValueError('Set open_z and grip_z: the Pico settings for the claw open, '
                             'and closed on the box')
        self._serial = None
        self._link: Optional[ClawLink] = None

        self._state_pub = self.create_publisher(
            String, '~/state', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_service(Trigger, '~/grip', self._on_grip)
        self.create_service(Trigger, '~/release', self._on_release)

        ok, message = self._call(lambda link: link.ping(self._timeout))
        if ok:
            self.get_logger().info(
                f'Pico answering on {self._port}; open z = {self._open_z:g}, '
                f'grip z = {self._grip_z:g}')
        else:
            self.get_logger().warn(f'Pico not answering yet: {message}')

    def _float(self, name, default):
        return float(self.declare_parameter(
            name, default, ParameterDescriptor(dynamic_typing=True)).value)

    def _on_grip(self, request, response):
        return self._move(response, self._grip_z, 'closed')

    def _on_release(self, request, response):
        return self._move(response, self._open_z, 'open')

    def _move(self, response, z: float, position: str):
        response.success, response.message = self._call(lambda link: link.move(z, self._timeout))
        if response.success:
            # The Pico answers before the servo has moved
            time.sleep(self._travel_time)
            response.message = f'claw {position} ({response.message})'
            self._state_pub.publish(String(data=position))
            self.get_logger().info(response.message)
        else:
            self.get_logger().error(f'Claw {position}: {response.message}')
        return response

    def _call(self, action) -> Tuple[bool, str]:
        try:
            if self._link is None:
                self._open()
            return action(self._link)
        except Exception as error:  # Serial errors: unplugged, wrong port, permissions
            self._close()
            return False, f'{self._port}: {error}'

    def _open(self) -> None:
        import serial  # pyserial; imported here so the tests don't need it
        # Opening the port doesn't restart the Pico (MicroPython ignores DTR), so the claw
        # doesn't move
        self._serial = serial.Serial(self._port, baudrate=115200, timeout=0.1)
        self._link = ClawLink(self._serial)

    def _close(self) -> None:
        if self._serial is not None:
            try:
                self._serial.close()
            except Exception:
                pass
        self._serial = None
        self._link = None


def main(args=None):
    rclpy.init(args=args)
    node = GripperNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node._close()
        node.destroy_node()
        rclpy.try_shutdown()

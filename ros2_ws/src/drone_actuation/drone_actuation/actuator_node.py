"""actuator_node: /release service -> servo. Backends: 'mock' (log only),
'serial' (writes 'O'/'C' to a microcontroller), 'http' (GET http://<host>/open for a
Wi-Fi MCU such as an ESP32-C3 riding on the drone)."""
import rclpy
from rclpy.node import Node
from drone_msgs.srv import Release


class ActuatorNode(Node):
    def __init__(self):
        super().__init__('actuator_node')
        self.declare_parameter('backend', 'mock')
        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('http_host', '192.168.4.1')
        self.backend = self.get_parameter('backend').value
        self.ser = None
        if self.backend == 'serial':
            import serial
            self.ser = serial.Serial(self.get_parameter('serial_port').value, self.get_parameter('baud').value, timeout=0.2)
        self.create_service(Release, '/release', self.on_release)
        self.get_logger().info(f'actuator backend: {self.backend}')

    def on_release(self, rq, rs):
        cmd = 'O' if rq.open else 'C'
        try:
            if self.backend == 'serial':
                self.ser.write(cmd.encode())
            elif self.backend == 'http':
                import urllib.request
                urllib.request.urlopen(f"http://{self.get_parameter('http_host').value}/{'open' if rq.open else 'close'}", timeout=1.0)
            self.get_logger().info(f'release {"OPEN" if rq.open else "CLOSE"} ({self.backend})')
            rs.success = True; rs.message = 'ok'
        except Exception as e:
            rs.success = False; rs.message = str(e); self.get_logger().error(f'release failed: {e}')
        return rs


def main():
    rclpy.init(); n = ActuatorNode()
    try: rclpy.spin(n)
    finally: n.destroy_node(); rclpy.shutdown()

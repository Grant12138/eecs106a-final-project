"""trial_logger: appends one CSV row per trial to data/trials.csv.
Logs time to release, state at release, estimated horizontal error and std at release.
The measured landing offset (tape measure) is entered afterwards with scripts/add_result.py."""
import csv, os, time
import rclpy
from rclpy.node import Node
from drone_msgs.msg import DeliveryStatus


class TrialLogger(Node):
    def __init__(self):
        super().__init__('trial_logger')
        self.declare_parameter('csv_path', os.path.expanduser('~/eecs106a-final-project/data/trials.csv'))
        self.declare_parameter('trial_name', time.strftime('%Y%m%d_%H%M%S'))
        self.path = self.get_parameter('csv_path').value
        self.t0 = None; self.done = False
        self.create_subscription(DeliveryStatus, '/delivery/status', self.on_status, 10)

    def on_status(self, m: DeliveryStatus):
        t = self.get_clock().now().nanoseconds * 1e-9
        if self.t0 is None and m.state != 'IDLE':
            self.t0 = t
        if m.state in ('TOUCHDOWN', 'RELEASE', 'DONE') and not self.done:
            self.done = True
            new = not os.path.exists(self.path)
            os.makedirs(os.path.dirname(self.path), exist_ok=True)
            with open(self.path, 'a', newline='') as f:
                w = csv.writer(f)
                if new:
                    w.writerow(['trial', 'time_to_commit_s', 'est_h_error_m', 'est_std_m', 'measured_offset_m', 'success', 'notes'])
                w.writerow([self.get_parameter('trial_name').value, round(t - self.t0, 2), round(m.horizontal_error, 3),
                            round(m.position_std, 3), '', '', ''])
            self.get_logger().info(f'trial logged to {self.path}')


def main():
    rclpy.init(); n = TrialLogger()
    try: rclpy.spin(n)
    finally: n.destroy_node(); rclpy.shutdown()

"""controller_node: /target/state + /drone/odom -> /cmd_vel, /delivery/status.
Calls /drone/land at touchdown (land mode) or /release then /drone/land (release mode)."""
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_srvs.srv import Trigger
from drone_msgs.msg import TargetState, DeliveryStatus
from drone_msgs.srv import Release
from drone_toolkit.frames import world_to_body_vel
from drone_toolkit.geometry import cov_xy_std, horizontal_distance, lead_point
from drone_toolkit.ros_conv import odom_pose_yaw, point_to_np, make_twist
from drone_toolkit.filters import RateLimiter
from .pd_controller import PDController, PDGains
from .state_machine import MissionFSM, Thresholds, Observation, State


class ControllerNode(Node):
    def __init__(self):
        super().__init__('controller_node')
        self.declare_parameters('', [
            ('rate_hz', 20.0), ('delivery_mode', 'land'),
            ('hover_height', 1.0), ('approach_offset_xyz', [0.0, 0.0, 1.0]),
            ('descent_rate', 0.25), ('touchdown_height', 0.25), ('blind_height', 0.6),
            ('lead_time', 0.0), ('kff', 0.0), ('kp', [0.8, 0.8, 0.6]), ('kd', [0.3, 0.3, 0.2]),
            ('v_max', [0.5, 0.5, 0.4]), ('accel_max', [1.0, 1.0, 1.0]),
            ('commit_radius', 0.10), ('commit_std_max', 0.08), ('align_hold_time', 1.0),
            ('search_yaw_rate', 0.4), ('auto_start', True), ('target_stale_s', 5.0),
        ])
        g = self.p = lambda n: self.get_parameter(n).value
        self.pd = PDController(PDGains(kp=np.array(g('kp')), kd=np.array(g('kd')), kff=g('kff'), v_max=np.array(g('v_max'))))
        self.limiter = RateLimiter(g('accel_max'))
        self.fsm = MissionFSM(Thresholds(mode=g('delivery_mode'), commit_radius=g('commit_radius'),
                                         commit_std_max=g('commit_std_max'), align_hold_time=g('align_hold_time'),
                                         touchdown_height=g('touchdown_height'), blind_height=g('blind_height')))
        self.odom = None; self.target = None; self.t_prev = None
        self.create_subscription(Odometry, '/drone/odom', lambda m: setattr(self, 'odom', m), 10)
        self.create_subscription(TargetState, '/target/state', lambda m: setattr(self, 'target', m), 10)
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_status = self.create_publisher(DeliveryStatus, '/delivery/status', 10)
        self.release_cli = self.create_client(Release, '/release')
        self.land_cli = self.create_client(Trigger, '/drone/land')
        self.create_service(Trigger, '/mission/start', self.srv_start)
        self.create_timer(1.0 / g('rate_hz'), self.tick)
        if g('auto_start'):
            self.fsm.start(self.now())
        self.get_logger().info(f"controller up, delivery_mode={g('delivery_mode')}")

    def now(self): return self.get_clock().now().nanoseconds * 1e-9

    def srv_start(self, rq, rs):
        self.fsm.start(self.now()); self.pd.reset(); self.limiter.reset(); rs.success = True; return rs

    def tick(self):
        if self.odom is None:
            return
        g, t = self.p, self.now()
        dt = 0.0 if self.t_prev is None else t - self.t_prev; self.t_prev = t
        drone, yaw = odom_pose_yaw(self.odom)
        offset = np.array(g('approach_offset_xyz'))

        have_target = self.target is not None and self.target.time_since_detection < g('target_stale_s')
        if have_target:
            tgt = point_to_np(self.target.position); vel = point_to_np(self.target.velocity)
            std = cov_xy_std(np.array(self.target.covariance).reshape(6, 6))
            err_h = horizontal_distance(lead_point(tgt, vel, g('lead_time')), drone)
            obs = Observation(t, self.target.detected, self.target.time_since_detection, err_h, std, height=drone[2])
        else:
            tsd = 1e9 if self.target is None else self.target.time_since_detection
            obs = Observation(t, False, tsd, 1e9, 1e9, height=drone[2])
        state = self.fsm.step(obs)

        v_world = np.zeros(3); yaw_rate = 0.0
        if state == State.SEARCH:
            yaw_rate = g('search_yaw_rate')
            v_world[2] = float(np.clip(g('hover_height') - drone[2], -0.3, 0.3))
        elif state in (State.APPROACH, State.ALIGN) and have_target:
            v_world, _, _ = self.pd.compute(drone, tgt, t, vel, offset=offset, lead_time=g('lead_time'))
        elif state == State.DESCEND and have_target:
            # keep servoing in xy on the (predicted) target, descend at a fixed rate
            v_world, _, _ = self.pd.compute(drone, tgt, t, vel, offset=(offset[0], offset[1], 0.0), lead_time=g('lead_time'))
            v_world[2] = -g('descent_rate')
        elif state == State.RETREAT:
            v_world[2] = 0.3

        if self.fsm.release_commanded:
            self.fsm.release_commanded = False
            if self.release_cli.service_is_ready():
                self.release_cli.call_async(Release.Request(open=True))
            self.get_logger().info('RELEASE commanded')
        if self.fsm.land_commanded:
            self.fsm.land_commanded = False
            if self.land_cli.service_is_ready():
                self.land_cli.call_async(Trigger.Request())
            self.get_logger().info(f'LAND commanded (state {state.name})')

        v_world = self.limiter.update(v_world, dt)
        self.pub_cmd.publish(make_twist(world_to_body_vel(v_world, yaw), yaw_rate))
        st = DeliveryStatus(); st.header.stamp = self.get_clock().now().to_msg(); st.state = state.name
        st.horizontal_error = float(obs.horizontal_error if obs.horizontal_error < 1e8 else -1.0)
        st.position_std = float(obs.position_std if obs.position_std < 1e8 else -1.0)
        self.pub_status.publish(st)


def main():
    rclpy.init(); n = ControllerNode()
    try: rclpy.spin(n)
    finally: n.destroy_node(); rclpy.shutdown()

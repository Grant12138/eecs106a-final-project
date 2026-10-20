"""ROS message <-> numpy conversions. Import only inside ROS nodes."""
import numpy as np
from geometry_msgs.msg import Twist, Pose, Point, Vector3
from nav_msgs.msg import Odometry
from .frames import yaw_from_quat, quat_from_yaw


def point_to_np(p) -> np.ndarray:
    return np.array([p.x, p.y, p.z], float)


def np_to_point(v, cls=Point):
    m = cls(); m.x, m.y, m.z = map(float, v); return m


def np_to_vector3(v): return np_to_point(v, Vector3)


def odom_pose_yaw(od: Odometry):
    p = od.pose.pose
    q = p.orientation
    return point_to_np(p.position), yaw_from_quat(q.x, q.y, q.z, q.w)


def make_odom(pos, yaw: float, stamp, frame='odom', child='base_link') -> Odometry:
    od = Odometry(); od.header.stamp = stamp; od.header.frame_id = frame; od.child_frame_id = child
    od.pose.pose.position = np_to_point(pos)
    q = od.pose.pose.orientation; q.x, q.y, q.z, q.w = quat_from_yaw(yaw)
    return od


def make_twist(v_body=(0, 0, 0), yaw_rate: float = 0.0) -> Twist:
    t = Twist(); t.linear.x, t.linear.y, t.linear.z = map(float, v_body); t.angular.z = float(yaw_rate)
    return t


def pose_from_R_t(R, t) -> Pose:
    from .frames import quat_from_matrix
    p = Pose(); p.position = np_to_point(t)
    p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = quat_from_matrix(R)
    return p


def stamp_to_sec(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9

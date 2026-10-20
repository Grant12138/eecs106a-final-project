"""vision_node: /camera/image_raw + /camera/camera_info -> /target/detection (TargetDetection).
Also publishes /target/debug_image when `publish_debug` is true."""
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
from drone_msgs.msg import TargetDetection
from drone_toolkit.ros_conv import pose_from_R_t
from drone_toolkit.frames import rodrigues_to_matrix
from .aruco_detector import ArucoDetector


class VisionNode(Node):
    def __init__(self):
        super().__init__('vision_node')
        self.declare_parameter('marker_length_m', 0.15)
        self.declare_parameter('target_id', 0)
        self.declare_parameter('publish_debug', True)
        self.bridge = CvBridge()
        self.detector = None
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, 5)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, 5)
        self.pub = self.create_publisher(TargetDetection, '/target/detection', 10)
        self.pub_dbg = self.create_publisher(Image, '/target/debug_image', 2)

    def on_info(self, ci: CameraInfo):
        if self.detector is None:
            K = np.array(ci.k).reshape(3, 3); D = np.array(ci.d) if len(ci.d) else np.zeros(5)
            self.detector = ArucoDetector(K, D, self.get_parameter('marker_length_m').value)
            self.get_logger().info('camera info received, detector ready')

    def on_image(self, msg: Image):
        if self.detector is None:
            return
        img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        dets = self.detector.detect(img, self.get_parameter('target_id').value)
        for d in dets:
            m = TargetDetection(); m.header = msg.header; m.type = TargetDetection.TYPE_ARUCO
            m.id = d.marker_id
            m.pose = pose_from_R_t(rodrigues_to_matrix(d.rvec), d.tvec)
            m.covariance = d.covariance().flatten().tolist()
            m.pixel_size = d.pixel_size; m.reprojection_error = d.reprojection_error
            self.pub.publish(m)
        if self.get_parameter('publish_debug').value:
            dbg = self.bridge.cv2_to_imgmsg(self.detector.draw(img, dets), 'bgr8'); dbg.header = msg.header
            self.pub_dbg.publish(dbg)


def main():
    rclpy.init(); n = VisionNode()
    try: rclpy.spin(n)
    finally: n.destroy_node(); rclpy.shutdown()

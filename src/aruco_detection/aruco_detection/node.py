"""Detect ArUco tags and publish their camera-relative poses to RTAB-Map."""

import cv2
from cv_bridge import CvBridge, CvBridgeError
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rtabmap_msgs.msg import LandmarkDetection
from sensor_msgs.msg import CameraInfo, Image

from aruco_detection.detector import ArucoPoseDetector


class ArucoDetection(Node):
    def __init__(self):
        super().__init__('aruco_detection')
        self.declare_parameter('image_topic', '/front_rgbd/color/image_raw')
        self.declare_parameter('camera_info_topic', '/front_rgbd/camera_info')
        self.declare_parameter('marker_size', 0.2)  # Black square side in meters.
        self.marker_size = self.get_parameter('marker_size').value
        self.detector = ArucoPoseDetector(self.marker_size)
        self.bridge = CvBridge()
        self.camera_info = None
        self.publisher = self.create_publisher(
            LandmarkDetection, '/rtabmap/landmark_detection', 10)
        self.info_subscription = self.create_subscription(
            CameraInfo, self.get_parameter('camera_info_topic').value,
            self.camera_info_callback, qos_profile_sensor_data)
        self.image_subscription = self.create_subscription(
            Image, self.get_parameter('image_topic').value,
            self.image_callback, qos_profile_sensor_data)

    def camera_info_callback(self, message):
        """Keep the calibration for the raw camera images."""
        if message.k[0] > 0 and message.k[4] > 0:
            self.camera_info = message

    def image_callback(self, message):
        """Estimate each tag pose and publish a landmark observation."""
        if self.camera_info is None:
            return
        try:
            gray = self.bridge.imgmsg_to_cv2(message, desired_encoding='mono8')
            for tag_id, _, rvec, tvec in self.detector.detect(gray, self.camera_info):
                landmark = LandmarkDetection()
                landmark.header = message.header
                # RTAB-Map requires positive IDs; ArUco IDs start at zero.
                landmark.id = int(tag_id) + 1
                landmark.size = float(self.marker_size)
                pose = landmark.pose.pose
                pose.position.x, pose.position.y, pose.position.z = map(
                    float, tvec.flatten())
                # OpenCV's +Z is the tag normal; landmark arrows use +X.
                # Rotate the local frame so +X points out of the tag face.
                rotation, _ = cv2.Rodrigues(rvec)
                rotation = rotation @ np.array([
                    [0., 0., -1.], [0., 1., 0.], [1., 0., 0.],
                ])
                rvec, _ = cv2.Rodrigues(rotation)
                angle = np.linalg.norm(rvec)
                # Convert axis-angle to a quaternion, including zero rotation.
                xyz = rvec.flatten() * (0.5 * np.sinc(angle / (2 * np.pi)))
                pose.orientation.x, pose.orientation.y, pose.orientation.z = map(
                    float, xyz)
                pose.orientation.w = float(np.cos(angle / 2))
                self.publisher.publish(landmark)
        except (CvBridgeError, cv2.error) as error:
            self.get_logger().error(f'Could not process image: {error}')


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ArucoDetection()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

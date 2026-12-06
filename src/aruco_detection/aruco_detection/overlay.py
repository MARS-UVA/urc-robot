"""Publish transparent bounding boxes and range labels over camera images."""

import cv2
from cv_bridge import CvBridge, CvBridgeError
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from aruco_detection.detector import ArucoPoseDetector


class ArucoOverlay(Node):
    """Render detections into a separate BGRA image aligned to the source frame."""

    def __init__(self):
        super().__init__('aruco_overlay')
        self.declare_parameter('image_topic', '/front_rgbd/color/image_raw')
        self.declare_parameter('camera_info_topic', '/front_rgbd/camera_info')
        self.declare_parameter('overlay_topic', '/front_rgbd/aruco/overlay')
        self.declare_parameter('marker_size', 0.2)
        self.detector = ArucoPoseDetector(self.get_parameter('marker_size').value)
        self.bridge = CvBridge()
        self.camera_info = None
        self.publisher = self.create_publisher(
            Image, self.get_parameter('overlay_topic').value, qos_profile_sensor_data)
        self.info_subscription = self.create_subscription(
            CameraInfo, self.get_parameter('camera_info_topic').value,
            self.camera_info_callback, qos_profile_sensor_data)
        self.image_subscription = self.create_subscription(
            Image, self.get_parameter('image_topic').value,
            self.image_callback, qos_profile_sensor_data)

    def camera_info_callback(self, message):
        """Cache calibrated raw-image intrinsics."""
        if message.k[0] > 0 and message.k[4] > 0:
            self.camera_info = message

    def image_callback(self, message):
        """Publish an overlay for every frame, clearing old boxes on empty frames."""
        overlay = np.zeros((message.height, message.width, 4), dtype=np.uint8)
        info = self.camera_info
        calibrated = (
            info is not None and info.width == message.width and
            info.height == message.height and
            info.header.frame_id == message.header.frame_id
        )
        if calibrated:
            try:
                gray = self.bridge.imgmsg_to_cv2(message, desired_encoding='mono8')
                for tag_id, corners, _, tvec in self.detector.detect(gray, info):
                    self.draw_detection(
                        overlay, tag_id, corners, float(np.linalg.norm(tvec)))
            except (CvBridgeError, cv2.error) as error:
                # Do not leave stale detections visible if this image is invalid.
                overlay.fill(0)
                self.get_logger().error(f'Could not process image: {error}')
        else:
            self.get_logger().warning(
                'Waiting for calibration matching the image frame and dimensions',
                throttle_duration_sec=5.0)
        annotated = self.bridge.cv2_to_imgmsg(overlay, encoding='bgra8')
        annotated.header = message.header
        self.publisher.publish(annotated)

    @staticmethod
    def draw_detection(overlay, tag_id, corners, distance):
        """Draw a green box and the camera-to-tag-center distance in meters."""
        height, width = overlay.shape[:2]
        left, top = np.floor(corners.min(axis=0)).astype(int)
        right, bottom = np.ceil(corners.max(axis=0)).astype(int)
        color = (60, 255, 60, 255)  # BGRA, opaque only where drawn.
        cv2.rectangle(overlay, (left, top), (right, bottom), color, 2)
        label = f'Tag {tag_id}: {distance:.2f} m'
        font = cv2.FONT_HERSHEY_SIMPLEX
        (text_width, text_height), baseline = cv2.getTextSize(label, font, 0.5, 1)
        x = max(0, min(left, width - text_width - 4))
        y = (top - baseline - 5 if top > text_height + baseline + 5
             else bottom + text_height + 5)
        y = max(text_height + 2, min(y, height - baseline - 2))
        cv2.rectangle(overlay, (x, y - text_height - 2),
                      (x + text_width + 4, y + baseline + 2), (0, 0, 0, 180), -1)
        cv2.putText(overlay, label, (x + 2, y), font, 0.5, color, 1, cv2.LINE_AA)


def main(args=None):
    """Run the overlay publisher."""
    rclpy.init(args=args)
    node = None
    try:
        node = ArucoOverlay()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

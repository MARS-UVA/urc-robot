"""Verify real OpenCV detections produce aligned overlays and landmark poses."""

from copy import deepcopy
from pathlib import Path

import cv2
from cv_bridge import CvBridge
import numpy as np
import pytest
import rclpy
from sensor_msgs.msg import CameraInfo

from aruco_detection.node import ArucoDetection
from aruco_detection.detector import ArucoPoseDetector
from aruco_detection.overlay import ArucoOverlay


@pytest.fixture(scope='module', autouse=True)
def ros_context():
    """Provide ROS message and node support for the image callback tests."""
    rclpy.init()
    yield
    rclpy.shutdown()


def camera_frame(tag=True, left=220):
    """Create a calibrated 20 cm tag at approximately 0.8 m from the camera."""
    image = np.full((480, 640), 255, dtype=np.uint8)
    if tag:
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        if hasattr(cv2.aruco, 'generateImageMarker'):
            marker = cv2.aruco.generateImageMarker(dictionary, 7, 200)
        else:
            marker = cv2.aruco.drawMarker(dictionary, 7, 200)
        image[140:340, left:left + 200] = marker
    message = CvBridge().cv2_to_imgmsg(image, encoding='mono8')
    message.header.frame_id = 'camera_optical_frame'
    message.header.stamp.sec = 123
    message.header.stamp.nanosec = 456
    info = CameraInfo()
    info.header = deepcopy(message.header)
    info.width, info.height = 640, 480
    info.k = [800., 0., 320., 0., 800., 240., 0., 0., 1.]
    info.d = [0.] * 5
    return message, info


@pytest.mark.parametrize('left, distance', [(220, '0.80'), (420, '0.83')])
def test_overlay_alignment_range_and_clearing(monkeypatch, left, distance):
    """Retain source metadata, draw the measured range, and clear vanished tags."""
    node = ArucoOverlay()
    try:
        published, labels = [], []
        monkeypatch.setattr(node.publisher, 'publish', published.append)
        original_put_text = cv2.putText

        def capture_label(image, label, *args):
            labels.append(label)
            return original_put_text(image, label, *args)

        monkeypatch.setattr(cv2, 'putText', capture_label)
        message, info = camera_frame(left=left)
        node.camera_info_callback(info)
        node.image_callback(message)
        result = published[-1]
        assert result.header == message.header
        assert result.encoding == 'bgra8'
        assert (result.width, result.height) == (640, 480)
        pixels = CvBridge().imgmsg_to_cv2(result, desired_encoding='bgra8')
        assert pixels[140, left, 3] == 255  # Detected bounding box corner.
        assert pixels[0, 0, 3] == 0  # Camera remains visible elsewhere.
        assert labels == [f'Tag 7: {distance} m']

        blank, _ = camera_frame(tag=False)
        node.image_callback(blank)
        cleared = CvBridge().imgmsg_to_cv2(published[-1], desired_encoding='bgra8')
        assert not cleared.any()
    finally:
        node.destroy_node()


@pytest.mark.parametrize('calibration', ['missing', 'wrong_frame', 'wrong_size'])
def test_overlay_requires_matching_calibration(monkeypatch, calibration):
    """Never label a range using absent or unrelated camera calibration."""
    node = ArucoOverlay()
    try:
        published = []
        monkeypatch.setattr(node.publisher, 'publish', published.append)
        message, info = camera_frame()
        if calibration == 'wrong_frame':
            info.header.frame_id = 'other_camera'
            message.header.frame_id = 'camera_optical_frame'
        elif calibration == 'wrong_size':
            info.width = 1280
        if calibration != 'missing':
            node.camera_info_callback(info)
        node.image_callback(message)
        pixels = CvBridge().imgmsg_to_cv2(published[-1], desired_encoding='bgra8')
        assert not pixels.any()
    finally:
        node.destroy_node()


def test_shared_detector_preserves_landmarks(monkeypatch):
    """Keep the landmark ID offset, metric pose, and surface-normal orientation."""
    node = ArucoDetection()
    try:
        published = []
        monkeypatch.setattr(node.publisher, 'publish', published.append)
        message, info = camera_frame()
        node.camera_info_callback(info)
        node.image_callback(message)
        assert len(published) == 1
        landmark = published[0]
        assert landmark.id == 8
        assert landmark.size == pytest.approx(0.2)
        assert landmark.header == message.header
        assert landmark.pose.pose.position.z == pytest.approx(0.8, abs=0.01)
        q = landmark.pose.pose.orientation
        assert np.linalg.norm([q.x, q.y, q.z, q.w]) == pytest.approx(1.)
        assert 2 * (q.x * q.z - q.w * q.y) < -0.99
    finally:
        node.destroy_node()


def test_tag_zero_in_gazebo_camera_frame():
    """Detect tag 0 once, alongside 1 and 2, in the previously rejected view."""
    image = cv2.imread(str(Path(__file__).parent / 'data' / 'tag_zero_camera.png'), 0)
    assert image is not None
    _, info = camera_frame()
    info.k = [337.20964008990796, 0., 320.,
              0., 337.209640089908, 240., 0., 0., 1.]
    detections = list(ArucoPoseDetector(0.2).detect(image, info))
    assert sorted(tag_id for tag_id, _, _, _ in detections) == [0, 1, 2]

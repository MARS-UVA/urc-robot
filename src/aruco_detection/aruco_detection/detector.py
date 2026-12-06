"""Shared OpenCV detection and camera-relative pose estimation."""

import cv2
import numpy as np


class ArucoPoseDetector:
    """Estimate poses assuming all observed tags have the supplied side length."""

    def __init__(self, marker_size):
        if not np.isfinite(marker_size) or marker_size <= 0:
            raise ValueError('marker_size must be positive and finite')
        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.parameters = (
            cv2.aruco.DetectorParameters_create()
            if hasattr(cv2.aruco, 'DetectorParameters_create')
            else cv2.aruco.DetectorParameters()
        )
        self.parameters.adaptiveThreshConstant = 3
        # OpenCV 4.6 rejects tag 0 in the Gazebo view with its default 0.03.
        self.parameters.polygonalApproxAccuracyRate = 0.02
        self.parameters.errorCorrectionRate = 3.0
        self.detector = (
            cv2.aruco.ArucoDetector(self.dictionary, self.parameters)
            if hasattr(cv2.aruco, 'ArucoDetector') else None
        )
        half = marker_size / 2
        self.object_points = np.array([
            [-half, half, 0], [half, half, 0],
            [half, -half, 0], [-half, -half, 0],
        ], dtype=np.float64)

    def detect(self, gray, camera_info):
        """Yield (ArUco ID, pixel corners, rotation, translation) per valid tag."""
        if self.detector is not None:
            corners, ids, _ = self.detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(
                gray, self.dictionary, parameters=self.parameters)
        if ids is None:
            return
        camera_matrix = np.array(camera_info.k).reshape(3, 3)
        distortion = np.array(camera_info.d, dtype=np.float64)
        for tag_corners, tag_id in zip(corners, ids.flatten()):
            success, rvec, tvec = cv2.solvePnP(
                self.object_points, tag_corners, camera_matrix, distortion,
                flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if (success and np.isfinite(rvec).all() and
                    np.isfinite(tvec).all() and tvec[2, 0] > 0):
                yield int(tag_id), tag_corners.reshape(4, 2), rvec, tvec

#!/usr/bin/env python2
# -*- coding: utf-8 -*-

import rospy
import cv2
import numpy as np
import time
import threading

from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import Pose

from krpc_user.msg import MarkerDetection
from krpc_user.msg import MarkerDetectionArray

from tf.transformations import quaternion_from_matrix


class ArucoDetector:

    def __init__(self):

        rospy.init_node('aruco_detector')

        # ==========================================
        # Camera calibration parameters
        # ==========================================

        # Camera parameters are received dynamically
        # from /camera_main/camera_info

        self.camera_matrix = None
        self.dist_coeffs = None

        self.camera_width = None
        self.camera_height = None

        self.camera_info_received = False
        self.camera_info_lock = threading.Lock()

        self.camera_info_subscriber = rospy.Subscriber(
            '/camera_main/camera_info',
            CameraInfo,
            self.camera_info_callback,
            queue_size=1
        )

        # ==========================================
        # Kibo-RPC target marker configuration
        # ==========================================

        self.marker_length = 0.01512
        self.valid_ids = range(1, 13)

        # ==========================================
        # OpenCV 3.2 ArUco configuration
        # ==========================================

        self.dictionary = cv2.aruco.getPredefinedDictionary(
            cv2.aruco.DICT_4X4_50
        )

        self.parameters = cv2.aruco.DetectorParameters_create()

        self.bridge = CvBridge()

        # ==========================================
        # Processing time statistics
        # ==========================================

        self.processing_times = []
        self.statistics_interval = 100

        # ==========================================
        # Publisher: Marker detection results
        # ==========================================

        self.publisher = rospy.Publisher(
            '/aruco_detections',
            MarkerDetectionArray,
            queue_size=10
        )

        # ==========================================
        # Publisher: Annotated camera image
        # ==========================================

        self.image_publisher = rospy.Publisher(
            '/aruco_detections/image',
            Image,
            queue_size=1
        )

        # ==========================================
        # Subscriber: Main camera image
        # ==========================================

        self.image_subscriber = rospy.Subscriber(
            '/camera_main/image_raw',
            Image,
            self.image_callback,
            queue_size=1
        )

        rospy.loginfo("ArUco detector started.")
        rospy.loginfo("Dictionary: DICT_4X4_50")
        rospy.loginfo("Valid marker IDs: 1-12")
        rospy.loginfo("Marker size: %.4f m", self.marker_length)
        rospy.loginfo("Waiting for CameraInfo...")

    # ==============================================
    # CameraInfo callback
    # ==============================================

    def camera_info_callback(self, msg):

        camera_matrix = np.array(
            msg.K,
            dtype=np.float64
        ).reshape((3, 3))

        dist_coeffs = np.array(
            msg.D,
            dtype=np.float64
        ).reshape((-1, 1))

        if camera_matrix[0, 0] <= 0 or camera_matrix[1, 1] <= 0:
            rospy.logwarn("Invalid camera focal length.")
            return

        if camera_matrix[2, 2] == 0:
            rospy.logwarn("Invalid camera matrix.")
            return

        with self.camera_info_lock:

            self.camera_matrix = camera_matrix
            self.dist_coeffs = dist_coeffs

            self.camera_width = msg.width
            self.camera_height = msg.height

            first_received = not self.camera_info_received
            self.camera_info_received = True

        if first_received:
            rospy.loginfo("CameraInfo received successfully.")

            rospy.loginfo(
                "Camera resolution: %d x %d",
                msg.width,
                msg.height
            )

            rospy.loginfo(
                "Camera focal length: fx=%.3f, fy=%.3f",
                camera_matrix[0, 0],
                camera_matrix[1, 1]
            )

    # ==============================================
    # Get 3D object points of ArUco marker
    # ==============================================

    def get_object_points(self):

        half = self.marker_length / 2.0

        return np.array([
            [-half,  half, 0.0],
            [ half,  half, 0.0],
            [ half, -half, 0.0],
            [-half, -half, 0.0]
        ], dtype=np.float64)

    # ==============================================
    # Estimate marker 3D pose
    # ==============================================

    def estimate_pose(self, corners, camera_matrix, dist_coeffs):

        object_points = self.get_object_points()

        image_points = corners.reshape(
            (4, 2)
        ).astype(np.float64)

        success, rvec, tvec = cv2.solvePnP(
            object_points,
            image_points,
            camera_matrix,
            dist_coeffs,
            flags=cv2.SOLVEPNP_ITERATIVE
        )

        if not success:
            return None

        # Calculate reprojection error

        projected, _ = cv2.projectPoints(
            object_points,
            rvec,
            tvec,
            camera_matrix,
            dist_coeffs
        )

        projected = projected.reshape((4, 2))

        errors = np.linalg.norm(
            projected - image_points,
            axis=1
        )

        reprojection_error = float(np.mean(errors))

        # OpenCV camera coordinates -> cameraF_link coordinates
        camera_to_link = np.array([
            [ 0.0,  0.0,  1.0],
            [-1.0,  0.0,  0.0],
            [ 0.0, -1.0,  0.0]
        ], dtype=np.float64)

        # Rotation vector -> rotation matrix
        rotation_matrix_cv, _ = cv2.Rodrigues(rvec)

        # Transform marker orientation into cameraF_link
        rotation_matrix_link = np.dot(
            camera_to_link,
            rotation_matrix_cv
        )

        transform = np.eye(4)
        transform[:3, :3] = rotation_matrix_link

        quaternion = quaternion_from_matrix(transform)

        # Transform marker position into cameraF_link
        tvec_link = np.dot(
            camera_to_link,
            tvec.reshape(3)
        )

        # Create ROS Pose message
        pose = Pose()

        pose.position.x = float(tvec_link[0])
        pose.position.y = float(tvec_link[1])
        pose.position.z = float(tvec_link[2])

        pose.orientation.x = float(quaternion[0])
        pose.orientation.y = float(quaternion[1])
        pose.orientation.z = float(quaternion[2])
        pose.orientation.w = float(quaternion[3])

        return pose, reprojection_error

    # ==============================================
    # Processing time statistics
    # ==============================================

    def update_processing_statistics(self, processing_time):

        self.processing_times.append(processing_time)

        if len(self.processing_times) >= self.statistics_interval:

            average_time = np.mean(self.processing_times)
            minimum_time = np.min(self.processing_times)
            maximum_time = np.max(self.processing_times)

            rospy.loginfo(
                "Processing time over %d frames | "
                "Average: %.3f ms | "
                "Min: %.3f ms | "
                "Max: %.3f ms",
                len(self.processing_times),
                average_time,
                minimum_time,
                maximum_time
            )

            self.processing_times = []

    # ==============================================
    # Main camera image callback
    # ==============================================

    def image_callback(self, msg):

        start_time = time.time()

        # ------------------------------------------
        # Get current camera calibration
        # ------------------------------------------

        with self.camera_info_lock:

            if not self.camera_info_received:
                rospy.logwarn_throttle(
                    5.0,
                    "Waiting for CameraInfo..."
                )
                return

            camera_matrix = self.camera_matrix.copy()
            dist_coeffs = self.dist_coeffs.copy()

            camera_width = self.camera_width
            camera_height = self.camera_height

        # ------------------------------------------
        # Convert ROS image to OpenCV image
        # ------------------------------------------

        try:

            gray = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='mono8'
            )

            display_image = cv2.cvtColor(
                gray,
                cv2.COLOR_GRAY2BGR
            )

        except CvBridgeError as error:

            rospy.logerr(
                "Image conversion failed: %s",
                str(error)
            )

            return

        # ------------------------------------------
        # Check image resolution
        # ------------------------------------------

        image_height, image_width = gray.shape[:2]

        if image_width != camera_width or image_height != camera_height:

            rospy.logwarn_throttle(
                5.0,
                "Image resolution does not match CameraInfo."
            )

            return

        # ------------------------------------------
        # Detect ArUco markers
        # ------------------------------------------

        corners, ids, rejected = cv2.aruco.detectMarkers(
            gray,
            self.dictionary,
            parameters=self.parameters
        )

        result = MarkerDetectionArray()
        result.header = msg.header

        # ------------------------------------------
        # Process detected markers
        # ------------------------------------------

        if ids is not None:

            for i, marker_id in enumerate(ids.flatten()):

                if int(marker_id) not in self.valid_ids:
                    continue

                marker_corners = corners[i].reshape(
                    (4, 2)
                ).astype(int)

                # Draw green bounding box

                cv2.polylines(
                    display_image,
                    [marker_corners],
                    True,
                    (0, 255, 0),
                    2
                )

                # Estimate marker pose

                try:

                    estimate = self.estimate_pose(
                        corners[i],
                        camera_matrix,
                        dist_coeffs
                    )

                except cv2.error as error:

                    rospy.logerr(
                        "Pose estimation failed for marker %d: %s",
                        int(marker_id),
                        str(error)
                    )

                    continue

                if estimate is None:
                    continue

                pose, reprojection_error = estimate

                # ----------------------------------
                # Create ROS detection message
                # ----------------------------------

                detection = MarkerDetection()

                detection.marker_id = int(marker_id)
                detection.pose = pose
                detection.reprojection_error = reprojection_error

                result.detections.append(detection)

                x = int(marker_corners[0][0])
                y = int(marker_corners[0][1])

                # ----------------------------------
                # Draw marker ID
                # ----------------------------------

                cv2.putText(
                    display_image,
                    "ID: %d" % int(marker_id),
                    (x, max(y - 25, 20)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    (0, 255, 255),
                    2
                )

                # ----------------------------------
                # Draw XYZ coordinates
                # ----------------------------------

                position_text = "X: %.2f Y: %.2f Z: %.2f m" % (
                    pose.position.x,
                    pose.position.y,
                    pose.position.z
                )

                cv2.putText(
                    display_image,
                    position_text,
                    (x, min(
                        y + 25,
                        display_image.shape[0] - 10
                    )),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.45,
                    (255, 255, 255),
                    1
                )

                # ----------------------------------
                # Draw reprojection error
                # ----------------------------------

                error_text = "Error: %.3f px" % reprojection_error

                cv2.putText(
                    display_image,
                    error_text,
                    (x, min(
                        y + 45,
                        display_image.shape[0] - 10
                    )),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.45,
                    (255, 255, 255),
                    1
                )

                rospy.loginfo_throttle(
                    2.0,
                    "Marker %d | XYZ: (%.3f, %.3f, %.3f) m | "
                    "Reprojection error: %.3f px",
                    int(marker_id),
                    pose.position.x,
                    pose.position.y,
                    pose.position.z,
                    reprojection_error
                )
                )

        # ------------------------------------------
        # Publish detection messages
        # ------------------------------------------

        self.publisher.publish(result)

        # ------------------------------------------
        # Publish annotated image
        # ------------------------------------------

        try:

            image_msg = self.bridge.cv2_to_imgmsg(
                display_image,
                encoding='bgr8'
            )

            image_msg.header = msg.header

            self.image_publisher.publish(image_msg)

        except CvBridgeError as error:

            rospy.logerr(
                "Annotated image publishing failed: %s",
                str(error)
            )

        # ------------------------------------------
        # Processing time measurement
        # ------------------------------------------

        processing_time = (time.time() - start_time) * 1000.0

        self.update_processing_statistics(processing_time)


# ==============================================
# Main
# ==============================================

if __name__ == '__main__':

    try:

        detector = ArucoDetector()

        rospy.spin()

    except rospy.ROSInterruptException:

        pass

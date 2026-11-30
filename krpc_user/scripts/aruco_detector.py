#!/usr/bin/env python2
# -*- coding: utf-8 -*-

import rospy
import cv2
import numpy as np

from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import Pose
from krpc_user.msg import MarkerDetection
from krpc_user.msg import MarkerDetectionArray
from tf.transformations import quaternion_from_matrix


class ArucoDetector:

    def __init__(self):
        rospy.init_node('aruco_detector')

        # Camera calibration from the simulator CameraInfo
        self.camera_matrix = np.array([
            [476.7030836014194, 0.0, 400.5],
            [0.0, 476.7030836014194, 400.5],
            [0.0, 0.0, 1.0]
        ], dtype=np.float64)

        self.dist_coeffs = np.zeros((5, 1), dtype=np.float64)

        # Kibo-RPC target marker configuration
        self.marker_length = 0.1134
        self.valid_ids = range(1, 13)

        # OpenCV 3.2 ArUco API
        self.dictionary = cv2.aruco.getPredefinedDictionary(
            cv2.aruco.DICT_4X4_50
        )
        self.parameters = cv2.aruco.DetectorParameters_create()

        self.bridge = CvBridge()

        # Publisher: Marker detection results
        self.publisher = rospy.Publisher(
            '/aruco_detections',
            MarkerDetectionArray,
            queue_size=10
        )

        # Publisher: Annotated camera image
        self.image_publisher = rospy.Publisher(
            '/aruco_detections/image',
            Image,
            queue_size=1
        )

        # Subscriber: Main camera
        self.image_subscriber = rospy.Subscriber(
            '/camera_main/image_raw',
            Image,
            self.image_callback,
            queue_size=1
        )

        rospy.loginfo("ArUco detector started.")
        rospy.loginfo("Dictionary: DICT_4X4_50")
        rospy.loginfo("Valid marker IDs: 1-12")
        rospy.loginfo("Marker size: %.3f m", self.marker_length)

    def get_object_points(self):
        half = self.marker_length / 2.0

        # Corresponding to detected corner order:
        # top-left, top-right, bottom-right, bottom-left
        return np.array([
            [-half,  half, 0.0],
            [ half,  half, 0.0],
            [ half, -half, 0.0],
            [-half, -half, 0.0]
        ], dtype=np.float64)

    def estimate_pose(self, corners):
        object_points = self.get_object_points()

        image_points = corners.reshape((4, 2)).astype(np.float64)

        success, rvec, tvec = cv2.solvePnP(
            object_points,
            image_points,
            self.camera_matrix,
            self.dist_coeffs,
            flags=cv2.SOLVEPNP_ITERATIVE
        )

        if not success:
            return None

        # Calculate reprojection error
        projected, _ = cv2.projectPoints(
            object_points,
            rvec,
            tvec,
            self.camera_matrix,
            self.dist_coeffs
        )

        projected = projected.reshape((4, 2))
        errors = np.linalg.norm(
            projected - image_points,
            axis=1
        )
        reprojection_error = float(np.mean(errors))

        # Rotation vector -> rotation matrix
        rotation_matrix, _ = cv2.Rodrigues(rvec)

        transform = np.eye(4)
        transform[:3, :3] = rotation_matrix

        quaternion = quaternion_from_matrix(transform)

        pose = Pose()
        pose.position.x = float(tvec[0][0])
        pose.position.y = float(tvec[1][0])
        pose.position.z = float(tvec[2][0])

        pose.orientation.x = float(quaternion[0])
        pose.orientation.y = float(quaternion[1])
        pose.orientation.z = float(quaternion[2])
        pose.orientation.w = float(quaternion[3])

        return pose, reprojection_error

    def image_callback(self, msg):

        # Convert ROS image to OpenCV image
        try:
            gray = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='mono8'
            )

            # Convert grayscale to BGR for visualization
            display_image = cv2.cvtColor(
                gray,
                cv2.COLOR_GRAY2BGR
            )

        except CvBridgeError as error:
            rospy.logerr("Image conversion failed: %s", str(error))
            return

        # Detect ArUco markers
        corners, ids, rejected = cv2.aruco.detectMarkers(
            gray,
            self.dictionary,
            parameters=self.parameters
        )

        result = MarkerDetectionArray()
        result.header = msg.header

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
                estimate = self.estimate_pose(corners[i])

                if estimate is None:
                    continue

                pose, reprojection_error = estimate

                # Create ROS detection message
                detection = MarkerDetection()
                detection.marker_id = int(marker_id)
                detection.pose = pose
                detection.reprojection_error = reprojection_error

                result.detections.append(detection)

                x = int(marker_corners[0][0])
                y = int(marker_corners[0][1])

                # Draw marker ID in yellow
                cv2.putText(
                    display_image,
                    "ID: %d" % int(marker_id),
                    (x, max(y - 25, 20)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    (0, 255, 255),
                    2
                )

                # Draw XYZ coordinates in white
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

                # Draw reprojection error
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

                rospy.loginfo(
                    "Marker %d | XYZ: (%.3f, %.3f, %.3f) m | "
                    "Reprojection error: %.3f px",
                    int(marker_id),
                    pose.position.x,
                    pose.position.y,
                    pose.position.z,
                    reprojection_error
                )

        # Publish detection messages
        self.publisher.publish(result)

        # Publish annotated image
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


if __name__ == '__main__':
    try:
        detector = ArucoDetector()
        rospy.spin()

    except rospy.ROSInterruptException:
        pass
#!/usr/bin/env python2
from __future__ import print_function

import json
import math
import threading
from collections import deque

import rospy
import tf

from ib2_msgs.msg import Navigation
from krpc_user.msg import MarkerDetectionArray, MarkerPose


class Observer(object):

    def __init__(self):
        # ROS parameters
        self.nav_topic = rospy.get_param(
            '~navigation_topic', '/sensor_fusion/navigation')
        self.detection_topic = rospy.get_param(
            '~detection_topic', '/glueckspilz/aruco')

        self.gt_path = rospy.get_param(
            '~ground_truth',
            '/tmp/share/logs/latest/cheat_sheet.json')

        self.max_time_diff = rospy.get_param(
            '~max_time_difference', 0.05)

        self.max_reprojection_error = rospy.get_param(
            '~max_reprojection_error', 1.0)

        self.buffer_duration = rospy.get_param(
            '~navigation_buffer_duration', 5.0)

        # Camera position relative to Body, in metres.
        self.camera_offset = (0.14, 0.0, 0.0)

        # Navigation numeric pose is interpreted in DS coordinates.
        # Its frame_id currently incorrectly reports "iss_body".
        self.navigation_frame_assumption = "DS"

        self.nav_buffer = deque()
        self.lock = threading.Lock()
        self.count = 0

        self.checkpoints = self.load_ground_truth(self.gt_path)

        self.marker_pose_pub = rospy.Publisher(
            '/observer/marker_pose',
            MarkerPose,
            queue_size=20
        )

        rospy.Subscriber(
            self.nav_topic,
            Navigation,
            self.navigation_callback,
            queue_size=500
        )

        rospy.Subscriber(
            self.detection_topic,
            MarkerDetectionArray,
            self.detection_callback,
            queue_size=20
        )

        rospy.loginfo("Observer v1 started.")
        rospy.loginfo("Navigation topic: %s", self.nav_topic)
        rospy.loginfo("Detection topic: %s", self.detection_topic)
        rospy.loginfo("Ground truth: %s", self.gt_path)
        rospy.loginfo("Loaded %d checkpoints.", len(self.checkpoints))
        rospy.loginfo("Coordinate assumption: Navigation numeric pose = DS")
        rospy.loginfo("Camera offset in Body: %s", str(self.camera_offset))
        rospy.loginfo(
            "Maximum timestamp difference: %.3f s",
            self.max_time_diff
        )

    def load_ground_truth(self, path):
        with open(path, 'r') as f:
            data = json.load(f)

        checkpoints = {}

        for cp in data.get('Checkpoints', []):
            marker_id = int(cp['checkpointid'])

            marker_pose = cp.get('marker_pose')
            if marker_pose is None:
                rospy.logwarn(
                    "Checkpoint %d has no marker_pose.", marker_id)
                continue

            position = marker_pose['position']

            checkpoints[marker_id] = {
                'position': tuple(float(x) for x in position),
                'checkpoint_position': tuple(
                    float(x) for x in cp['position']),
                'attitude': cp.get('attitude', {})
            }

        return checkpoints

    def navigation_callback(self, msg):
        stamp = msg.pose.header.stamp

        if stamp == rospy.Time():
            return

        pose = msg.pose.pose

        entry = {
            'stamp': stamp,
            'position': (
                pose.position.x,
                pose.position.y,
                pose.position.z
            ),
            'orientation': (
                pose.orientation.x,
                pose.orientation.y,
                pose.orientation.z,
                pose.orientation.w
            ),
            'frame_id': msg.pose.header.frame_id
        }

        with self.lock:
            self.nav_buffer.append(entry)

            newest_time = stamp.to_sec()

            while self.nav_buffer:
                oldest_time = self.nav_buffer[0]['stamp'].to_sec()

                if newest_time - oldest_time > self.buffer_duration:
                    self.nav_buffer.popleft()
                else:
                    break

    def find_navigation(self, detection_stamp):
        target_time = detection_stamp.to_sec()

        with self.lock:
            if not self.nav_buffer:
                return None, None

            best = min(
                self.nav_buffer,
                key=lambda item: abs(
                    item['stamp'].to_sec() - target_time)
            )

        dt = abs(best['stamp'].to_sec() - target_time)

        if dt > self.max_time_diff:
            return None, dt

        return best, dt

    def rotate_vector(self, quaternion, vector):
        rotation = tf.transformations.quaternion_matrix(quaternion)

        result = rotation[0:3, 0:3].dot(vector)

        return (
            result[0],
            result[1],
            result[2]
        )

    def calculate_marker_ds_position(self, nav, marker_camera):
        # Camera -> Body.
        marker_body = (
            self.camera_offset[0] + marker_camera[0],
            self.camera_offset[1] + marker_camera[1],
            self.camera_offset[2] + marker_camera[2]
        )

        # Body -> DS.
        marker_offset_ds = self.rotate_vector(
            nav['orientation'],
            marker_body
        )

        # Relative position -> absolute DS position.
        return (
            nav['position'][0] + marker_offset_ds[0],
            nav['position'][1] + marker_offset_ds[1],
            nav['position'][2] + marker_offset_ds[2]
        )

    def position_error(self, estimated, ground_truth):
        error = tuple(
            estimated[i] - ground_truth[i]
            for i in range(3)
        )

        distance = math.sqrt(sum(x * x for x in error))

        return error, distance

    def detection_callback(self, msg):
        if not msg.detections:
            return

        detection_stamp = msg.header.stamp

        nav, time_diff = self.find_navigation(detection_stamp)

        if nav is None:
            rospy.logwarn_throttle(
                3.0,
                "No synchronized Navigation. Time difference: %s"
                % str(time_diff)
            )
            return

        if msg.header.frame_id != 'cameraF_link':
            rospy.logwarn_throttle(
                3.0,
                "Unexpected detection frame: %s" % msg.header.frame_id
            )
            return

        for det in msg.detections:
            marker_id = int(det.marker_id)

            if marker_id not in self.checkpoints:
                continue

            reprojection = float(det.reprojection_error)

            if math.isnan(reprojection) or math.isinf(reprojection):
                continue

            if reprojection > self.max_reprojection_error:
                continue

            marker_camera = (
                det.pose.position.x,
                det.pose.position.y,
                det.pose.position.z
            )

            marker_estimated_ds = self.calculate_marker_ds_position(
                nav, marker_camera
            )

            # Transform marker orientation from cameraF to DS.
            marker_camera_orientation = (
                det.pose.orientation.x,
                det.pose.orientation.y,
                det.pose.orientation.z,
                det.pose.orientation.w
            )

            marker_ds_orientation = tf.transformations.quaternion_multiply(
                nav['orientation'],
                marker_camera_orientation
            )

            # Construct and publish global marker pose.
            marker_pose_msg = MarkerPose()
            marker_pose_msg.header.stamp = detection_stamp
            marker_pose_msg.header.frame_id = 'DS'
            marker_pose_msg.marker_id = marker_id

            marker_pose_msg.pose.position.x = marker_estimated_ds[0]
            marker_pose_msg.pose.position.y = marker_estimated_ds[1]
            marker_pose_msg.pose.position.z = marker_estimated_ds[2]

            marker_pose_msg.pose.orientation.x = marker_ds_orientation[0]
            marker_pose_msg.pose.orientation.y = marker_ds_orientation[1]
            marker_pose_msg.pose.orientation.z = marker_ds_orientation[2]
            marker_pose_msg.pose.orientation.w = marker_ds_orientation[3]

            marker_pose_msg.reprojection_error = reprojection

            self.marker_pose_pub.publish(marker_pose_msg)

            marker_ground_truth_ds = self.checkpoints[
                marker_id]['position']

            error_vector, error_distance = self.position_error(
                marker_estimated_ds,
                marker_ground_truth_ds
            )

            self.count += 1

            rospy.loginfo(
                "Observer #%d | Marker %d | "
                "Estimated DS: [%.4f, %.4f, %.4f] | "
                "GT DS: [%.4f, %.4f, %.4f] | "
                "Error: %.4f m | "
                "Reprojection: %.3f px | "
                "Time diff: %.2f ms",
                self.count,
                marker_id,
                marker_estimated_ds[0],
                marker_estimated_ds[1],
                marker_estimated_ds[2],
                marker_ground_truth_ds[0],
                marker_ground_truth_ds[1],
                marker_ground_truth_ds[2],
                error_distance,
                reprojection,
                time_diff * 1000.0
            )


if __name__ == '__main__':
    rospy.init_node('observer')

    try:
        Observer()
        rospy.spin()

    except rospy.ROSInterruptException:
        pass
    except Exception as e:
        rospy.logfatal("Observer initialization failed: %s", str(e))
        raise

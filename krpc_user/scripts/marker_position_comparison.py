#!/usr/bin/env python2
from __future__ import print_function
import rospy
import tf
import math
from krpc_user.msg import MarkerDetectionArray

# URDF visual-origin positions in iss_body frame, metres.
MARKER_POS_ISS = {
    1: (11.936894, -4.927560, 4.962621),
    2: (11.936894, -6.449560, 4.925621),
    3: (11.936894, -6.789560, 5.120621),
    4: (11.936894, -7.657560, 5.120621),
    5: (11.936894, -9.230560, 4.805621),
    6: (11.217894, -5.371560, 5.851621),
    7: (11.936894, -4.927560, 5.271621),
    8: (10.823894, -8.255560, 3.759621),
    9: (9.889894, -5.542560, 5.657621),
    10: (10.925894, -9.327560, 3.759621),
    11: (10.572894, -10.671560, 4.413621),
    12: (10.994894, -3.476560, 5.745621),
}

BODY_FRAME = "body"
ISS_FRAME = "iss_body"
CAMERA_FRAME = "cameraF_link"


def unwrap_pose(p):
    # Accept Pose, PoseStamped, and PoseWithCovariance.
    if hasattr(p, 'pose'):
        p = p.pose
    if hasattr(p, 'pose'):
        p = p.pose
    return p


def transform_point(t, q, p):
    m = tf.transformations.quaternion_matrix(q)
    m[0:3, 3] = t
    out = m.dot([p[0], p[1], p[2], 1.0])
    return (out[0], out[1], out[2])
def opencv_to_gazebo_camera(p):
    """
    Convert OpenCV optical coordinates to Gazebo camera coordinates.

    OpenCV:
        X right, Y down, Z forward

    Gazebo camera:
        X forward, Y left, Z up
    """
    x, y, z = p
    return (z, -x, -y)

def length3(v):
    return math.sqrt(sum(x*x for x in v))


class ComparisonNode(object):
    def __init__(self):
        self.listener = tf.TransformListener()
        self.count = 0
        rospy.Subscriber('/glueckspilz/aruco', MarkerDetectionArray,
                         self.callback, queue_size=10)
        rospy.loginfo("Comparing ArUco position with URDF/Gazebo ground truth.")
        rospy.spin()

    def lookup(self, target, source, stamp):
        try:
            self.listener.waitForTransform(
                target, source, stamp, rospy.Duration(1.0)
            )
            return self.listener.lookupTransform(target, source, stamp)

        except (tf.LookupException, tf.ConnectivityException,
                tf.ExtrapolationException) as e:
            rospy.logwarn_throttle(
                3.0,
                "Timestamped TF unavailable. Skipping measurement: %s"
                % str(e)
            )
            raise

    def callback(self, msg):
        if not msg.detections:
            return
        stamp = msg.header.stamp
        try:
            t_bi, q_bi = self.lookup(BODY_FRAME, ISS_FRAME, stamp)
            t_bc, q_bc = self.lookup(BODY_FRAME, CAMERA_FRAME, stamp)
        except (tf.LookupException, tf.ConnectivityException,
                tf.ExtrapolationException) as e:
            rospy.logwarn_throttle(3.0, "TF lookup failed: %s" % str(e))
            return

        for det in msg.detections:
            mid = int(det.marker_id)
            if mid not in MARKER_POS_ISS:
                continue
            try:
                pose = unwrap_pose(det.pose)
                p_cam = (pose.position.x, pose.position.y, pose.position.z)
            except Exception as e:
                rospy.logerr_throttle(3.0, "Cannot read detection pose: %s" % str(e))
                continue

            # Ground truth position in body frame
            p_gt = transform_point(t_bi, q_bi, MARKER_POS_ISS[mid])

            # Original vision estimate (without coordinate conversion)
            p_vis_original = transform_point(t_bc, q_bc, p_cam)

            # Convert OpenCV coordinates to Gazebo camera coordinates
            p_cam_converted = opencv_to_gazebo_camera(p_cam)

            # Converted vision estimate
            p_vis_converted = transform_point(
                t_bc, q_bc, p_cam_converted
            )

            # Calculate position errors
            err_original = tuple(
                p_vis_original[i] - p_gt[i] for i in range(3)
            )

            err_converted = tuple(
                p_vis_converted[i] - p_gt[i] for i in range(3)
            )

            error_original = length3(err_original)
            error_converted = length3(err_converted)

            self.count += 1
            reproj = getattr(det, 'reprojection_error', float('nan'))

            print("")
            print("=" * 66)
            print("Detection #%d | Marker ID %d | stamp %.6f" %
                (self.count, mid, stamp.to_sec()))

            print("Ground truth (body): [%.4f, %.4f, %.4f] m" % p_gt)

            print("Original vision (body): [%.4f, %.4f, %.4f] m" %
                p_vis_original)

            print("Converted vision (body): [%.4f, %.4f, %.4f] m" %
                p_vis_converted)

            print("Original error vector: [%.4f, %.4f, %.4f] m" %
                err_original)

            print("Converted error vector: [%.4f, %.4f, %.4f] m" %
                err_converted)

            print("Original position error:  %.4f m" % error_original)
            print("Converted position error: %.4f m" % error_converted)

            print("Reprojection error: %.5f px" % reproj)
            print("=" * 66)


if __name__ == '__main__':
    rospy.init_node('marker_position_comparison')
    try:
        ComparisonNode()
    except rospy.ROSInterruptException:
        pass

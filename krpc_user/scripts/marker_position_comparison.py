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


def length3(v):
    return math.sqrt(sum(x*x for x in v))


class ComparisonNode(object):
    def __init__(self):
        self.listener = tf.TransformListener()
        self.count = 0
        rospy.Subscriber('/aruco_detections', MarkerDetectionArray,
                         self.callback, queue_size=10)
        rospy.loginfo("Comparing ArUco position with URDF/Gazebo ground truth.")
        rospy.spin()

    def lookup(self, target, source, stamp):
        try:
            self.listener.waitForTransform(target, source, stamp,
                                            rospy.Duration(0.5))
            return self.listener.lookupTransform(target, source, stamp)
        except (tf.LookupException, tf.ConnectivityException,
                tf.ExtrapolationException):
            rospy.logwarn_throttle(
                5.0, "Timestamped TF unavailable; falling back to latest TF. "
                     "Error values may be time-misaligned.")
            self.listener.waitForTransform(target, source, rospy.Time(0),
                                            rospy.Duration(0.5))
            return self.listener.lookupTransform(target, source, rospy.Time(0))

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

            p_gt = transform_point(t_bi, q_bi, MARKER_POS_ISS[mid])
            p_vis = transform_point(t_bc, q_bc, p_cam)
            err = tuple(p_vis[i] - p_gt[i] for i in range(3))
            self.count += 1
            reproj = getattr(det, 'reprojection_error', float('nan'))

            print("")
            print("=" * 66)
            print("Detection #%d | marker ID %d | stamp %.6f" %
                  (self.count, mid, stamp.to_sec()))
            print("Ground truth (body) : [% .4f, % .4f, % .4f] m" % p_gt)
            print("Vision estimate(body): [% .4f, % .4f, % .4f] m" % p_vis)
            print("Error (vision - GT)  : [% .4f, % .4f, % .4f] m" % err)
            print("Position error norm  : %.4f m" % length3(err))
            print("Reprojection error   : %s" % str(reproj))
            print("=" * 66)


if __name__ == '__main__':
    rospy.init_node('marker_position_comparison')
    try:
        ComparisonNode()
    except rospy.ROSInterruptException:
        pass

import rospy
import math
from krpc_user.msg import move_to_targetGoal
from geometry_msgs.msg import Pose
from krpc_user.msg import MotionMeasurement

# importing quaternion_from_euler is broken, replace with own method
def quaternion_from_euler(roll, pitch, yaw):
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)

    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    qw = cr * cp * cy + sr * sp * sy
    return [qx, qy, qz, qw]

def moveto(d, mover, offset = None):
    if not offset:
        offset = [0, 0, 0, 0, 0, 0]

    p = Pose()
    qx, qy, qz, qw = quaternion_from_euler(d[3] + offset[3], d[4] + offset[4], d[5] + offset[5])

    p.position.x = d[0] + offset[0]
    p.position.y = d[1] + offset[1]
    p.position.z = d[2] + offset[2]
    p.orientation.x = qx
    p.orientation.y = qy
    p.orientation.z = qz
    p.orientation.w = qw

    # move to pose
    goal = move_to_targetGoal()
    goal.target = p
    mover.send_goal(goal)

    while not rospy.is_shutdown():
        if mover.wait_for_result(rospy.Duration(0.2)):
            break

def get_name(i):
    names = [
        "X",
        "Y",
        "Z",
        "RX",
        "RY",
        "RZ"
    ]
    if i % 2 == 0: a = "Pos "
    else: a = "Neg "
    return a + names[i // 2]

def run_speed_test(mover, speed_test_pub):
    rospy.loginfo("Running movement test")
    half_pi = math.pi / 2

    #format: tx, ty, tz, rx, ry, rz (euler angles)
    start = [0.5, 0.25, 0.6, 0, 0, 0]
    tests = [
        [0.5, 0, 0, 0, 0, 0],
        [-0.5, 0, 0, 0, 0, 0],
        [0, 0.5, 0, 0, 0, 0],
        [0, -0.5, 0, 0, 0, 0],
        [0, 0, 0.5, 0, 0, 0],
        [0, 0, -0.5, 0, 0, 0],
        [0, 0, 0, half_pi, 0, 0],
        [0, 0, 0, -half_pi, 0, 0],
        [0, 0, 0, 0, half_pi, 0],
        [0, 0, 0, 0, -half_pi, 0],
        [0, 0, 0, 0, 0, half_pi],
        [0, 0, 0, 0, 0, -half_pi]
    ]

    for i in range(len(tests)):
        moveto(start, mover)
        speed_test_pub.publish(MotionMeasurement(action="start", measurement_name=get_name(i)))
        moveto(tests[i], mover, start)
        speed_test_pub.publish(MotionMeasurement(action="stop", measurement_name=get_name(i)))
    speed_test_pub.publish(MotionMeasurement(action="save", measurement_name=get_name(i)))


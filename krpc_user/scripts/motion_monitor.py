#!/usr/bin/env python3
import rospy
from krpc_user.msg import MotionMeasurement
from ib2_msgs.msg import Navigation
from copy import deepcopy
import csv
import os

class MotionMonitor:
    def __init__(self) -> None:
        rospy.init_node('motion_monitor')
        rospy.loginfo("motion_monitor started")
        # check if we are in speedtest mode
        speed_test = rospy.get_param("~speed_test", False)
        if not speed_test:
            return

        

        # subscribers
        rospy.Subscriber("/glueckspilz/motion_monitor", MotionMeasurement, self.mm_callback)
        rospy.Subscriber("/sensor_fusion/navigation", Navigation, self.nav_callback)

        self.data_storage = []
        self.index = 0

        self.active = False

    def mm_callback(self, msg):
        if msg.action == "start":
            self.data_storage.append({
                "stamp": [],
                "vx": [],
                "vy": [],
                "vz": [],
                "wx": [],
                "wy": [],
                "wz": [],
                "ax": [],
                "ay": [],
                "az": [],
            })
            self.active = True
            rospy.loginfo(f"Starting measurement {msg.measurement_name}")
        elif msg.action == "stop":
            self.active = False
            rospy.loginfo(f"Stopping measurement {msg.measurement_name}")
            self.index += 1
        elif msg.action == "save":
            self.save_to_csv()

    def nav_callback(self, msg):
        if not self.active:
            return

        i = self.index
        
        self.data_storage[i]["stamp"].append(msg.pose.header.stamp.to_sec())
        self.data_storage[i]["vx"].append(msg.twist.linear.x)
        self.data_storage[i]["vy"].append(msg.twist.linear.y)
        self.data_storage[i]["vz"].append(msg.twist.linear.z)
        self.data_storage[i]["wx"].append(msg.twist.angular.x)
        self.data_storage[i]["wy"].append(msg.twist.angular.y)
        self.data_storage[i]["wz"].append(msg.twist.angular.z)
        self.data_storage[i]["ax"].append(msg.a.x)
        self.data_storage[i]["ay"].append(msg.a.y)
        self.data_storage[i]["az"].append(msg.a.z)

    def spin(self):
        rospy.spin()

    def save_to_csv(self, filepath="/users/motion_logs/motion_data_all.csv"):
        valid_buffers = [(i, b) for i, b in enumerate(self.data_storage) if b.get("stamp")]
        if not valid_buffers:
            rospy.logwarn("No data collected; skipping export.")
            return
        keys = ["buffer_id"] + list(valid_buffers[0][1].keys())
        with open(filepath, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(keys)
            for idx, buf in valid_buffers:
                for row in zip(*buf.values()):
                    writer.writerow([idx, *row])

if __name__ == '__main__':
    MotionMonitor().spin()
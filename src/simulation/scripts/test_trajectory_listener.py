#!/usr/bin/env python3
"""
Test script to verify trajectory poster functionality
"""

import rospy
from pathplanner.msg import FrenetTrajectory
import time

def trajectory_callback(msg):
    rospy.loginfo(f"Received trajectory with {len(msg.points)} points")
    if len(msg.points) > 0:
        first_point = msg.points[0]
        last_point = msg.points[-1]
        rospy.loginfo(f"First point: x={first_point.x:.2f}, y={first_point.y:.2f}, t={first_point.t:.2f}")
        rospy.loginfo(f"Last point: x={last_point.x:.2f}, y={last_point.y:.2f}, t={last_point.t:.2f}")

def main():
    rospy.init_node('trajectory_test_listener')
    rospy.Subscriber('/planned_trajectory', FrenetTrajectory, trajectory_callback)
    rospy.loginfo("Listening for trajectory messages...")
    rospy.spin()

if __name__ == '__main__':
    main()

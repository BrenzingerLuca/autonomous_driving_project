#!/usr/bin/env python3
import rospy
import numpy as np
import yaml
from geometry_msgs.msg import PoseStamped
from actionlib_msgs.msg import GoalStatusArray


import os
def load_waypoints():
    default_path = os.path.join(os.path.dirname(__file__), '../config/waypoints.yaml')
    waypoints_path = rospy.get_param('~waypoints_file', default_path)
    if not os.path.isabs(waypoints_path):
        # If a relative path is given, resolve relative to this script
        waypoints_path = os.path.join(os.path.dirname(__file__), waypoints_path)
    rospy.loginfo(f"Loading waypoints from: {waypoints_path}")
    with open(waypoints_path, 'r') as f:
        waypoints_yaml = yaml.safe_load(f)
    return np.array(waypoints_yaml['waypoints'])

points = load_waypoints()

class WaypointFollower:
    def __init__(self, points):
        self.points = points
        self.index = 0
        self.pub = rospy.Publisher('move_base_simple/goal', PoseStamped, queue_size=1)
        self.status_received = False
        self.status_sub = rospy.Subscriber('/move_base/status', GoalStatusArray, self.status_cb)
        rospy.loginfo("Waiting for move_base to become ready...")
        # Wait for /move_base/status to publish at least once
        while not self.status_received and not rospy.is_shutdown():
            try:
                rospy.sleep(0.1)
            except rospy.ROSInterruptException:
                return
        rospy.loginfo("move_base is ready. Sending first goal.")
        self.send_next_goal()

    def send_next_goal(self):
        if self.index >= len(self.points):
            rospy.loginfo("All waypoints reached!")
            return
        x, y, yaw = self.points[self.index]
        pose = PoseStamped()
        pose.header.frame_id = "world"
        pose.header.stamp = rospy.Time.now()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = 0.0
        pose.pose.orientation.z = float(np.sin(yaw / 2))
        pose.pose.orientation.w = float(np.cos(yaw / 2))
        self.pub.publish(pose)
        rospy.loginfo(f"Sent goal {self.index+1}/{len(self.points)}: {self.points[self.index]}")
    
    def status_cb(self, msg):
        if not self.status_received:
            self.status_received = True
        if msg.status_list and msg.status_list[-1].status == 3:  # SUCCEEDED
            self.index += 1
            self.send_next_goal()

if __name__ == "__main__":
    rospy.init_node("waypoint_follower")
    WaypointFollower(points)
    rospy.spin()
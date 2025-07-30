#!/usr/bin/env python3
import rospy
import numpy as np
from geometry_msgs.msg import PoseStamped
from actionlib_msgs.msg import GoalStatusArray

# Replace with your actual waypoints (in meters, map frame)
points = np.array([
    [-13. ,  52.6],
    [164.6,  52.4],
    [233.4,  22.8],
    [134. ,   2.6],
    [122.4,  47. ],
    [ 45. ,  52.6],
    [ 32.4,   3.6],
    [-61.6,   0.6],
    [-62.8, -25.4],
    ])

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
        pose = PoseStamped()
        pose.header.frame_id = "world"
        pose.header.stamp = rospy.Time.now()
        pose.pose.position.x = float(self.points[self.index][0])
        pose.pose.position.y = float(self.points[self.index][1])
        pose.pose.position.z = 0.0
        pose.pose.orientation.w = 1.0  # Facing forward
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
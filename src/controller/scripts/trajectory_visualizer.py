#!/usr/bin/env python3

import rospy
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseArray

class TrajectoryVisualizerNode:
    def __init__(self):
        rospy.init_node('trajectory_visualizer_node')
        
        # Publishers
        self.pose_array_pub = rospy.Publisher('/controller/trajectory_visualization', PoseArray, queue_size=1)
        
        # Subscribers
        rospy.Subscriber('/local_planner/current_trajectory', Path, self.trajectory_cb)
        
        rospy.loginfo("Trajectory Visualizer node initialized")
    
    def trajectory_cb(self, msg):
        """Convert Path message to PoseArray for RViz visualization"""
        if not msg.poses:
            return
            
        pose_array = PoseArray()
        pose_array.header = msg.header
        pose_array.poses = [pose.pose for pose in msg.poses]

        pose_array.poses = pose_array.poses[::20]
        
        self.pose_array_pub.publish(pose_array)
        rospy.loginfo_throttle(5.0, f"Publishing trajectory with {len(pose_array.poses)} poses")

if __name__ == '__main__':
    try:
        node = TrajectoryVisualizerNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
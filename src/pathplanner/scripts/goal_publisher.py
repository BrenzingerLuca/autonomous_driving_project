#!/usr/bin/env python3

import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path

class GoalPublisher:
    def __init__(self):
        rospy.init_node('goal_publisher')
        
        # Parameters
        self.look_ahead_distance = rospy.get_param('~look_ahead_distance', 50.0)  # Distance ahead to set goal
        
        # Publishers and subscribers
        self.goal_pub = rospy.Publisher('/move_base_simple/goal', PoseStamped, queue_size=1)
        rospy.Subscriber('/planner_adapter/path/global_segment_path', Path, self.path_callback)
        
        rospy.loginfo("Goal publisher initialized")
        
    def path_callback(self, msg):
        """Process global path and publish goal"""
        if len(msg.poses) == 0:
            return
            
        # If the path has points, use the last point as a goal
        goal = PoseStamped()
        goal.header.stamp = rospy.Time.now()
        goal.header.frame_id = "world"
        goal.header = msg.header
        goal.pose = msg.poses[-1].pose
        self.goal_pub.publish(goal)
        rospy.loginfo(f"Published goal at ({goal.pose.position.x:.2f}, {goal.pose.position.y:.2f})")
    


if __name__ == '__main__':
    try:
        node = GoalPublisher()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass

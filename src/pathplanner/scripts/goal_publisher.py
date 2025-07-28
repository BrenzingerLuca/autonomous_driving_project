#!/usr/bin/env python3

import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path

class GoalPublisher:
    def __init__(self):
        rospy.init_node('goal_publisher')
        
        # Publishers and subscribers
        self.goal_pub = rospy.Publisher('/move_base_simple/goal', PoseStamped, queue_size=1)
        rospy.Subscriber('/planner_adapter/path/global_segment_path', Path, self.path_callback)
        
        rospy.loginfo("Goal publisher initialized")
        
    def path_callback(self, msg):
        # If the path has points, use the last point as a goal
        if len(msg.poses) > 0:
            goal = PoseStamped()
            goal.header = msg.header
            goal.pose = msg.poses[-1].pose
            
            # Publish the goal
            self.goal_pub.publish(goal)
            rospy.loginfo(f"Published goal at ({goal.pose.position.x}, {goal.pose.position.y})")

if __name__ == '__main__':
    try:
        node = GoalPublisher()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass

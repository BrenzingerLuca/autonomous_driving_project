#!/usr/bin/env python3
"""
Path Service Node
Provides a service to get the loaded path points for other nodes.
This is for future use by trajectory planning nodes.
"""

import rospy
from geometry_msgs.msg import Point
import pandas as pd
import os


class PathService:
    def __init__(self):
        rospy.init_node('path_service', anonymous=True)
        
        # Parameters
        self.path_file = rospy.get_param('~path_file', 
                                        '$(find pathplanner)/paths/octo_based/smoothed_v1.csv')
        
        # Load path data
        self.path_points = self.load_path()
        
        # Publish path points as a topic for other nodes to use
        self.path_pub = rospy.Publisher('/reference_path', Point, queue_size=len(self.path_points), latch=True)
        
        # Publish the path once
        self.publish_path()
        
        rospy.loginfo("Path Service initialized")
        rospy.loginfo(f"Loaded {len(self.path_points)} path points")
        rospy.loginfo("Path points published on topic: /reference_path")

    def load_path(self):
        """Load path from CSV file."""
        try:
            # Resolve ROS package path
            path_file = self.path_file.replace('$(find pathplanner)', 
                                             rospy.get_param('/pathplanner_package_path', 
                                                           os.path.expanduser('~/catkin_ws/src/pathplanner')))
            
            # If path is still relative, make it absolute
            if not os.path.isabs(path_file):
                # Try relative to pathplanner package
                package_path = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
                path_file = os.path.join(package_path, path_file)
            
            rospy.loginfo(f"Loading path from: {path_file}")
            
            # Load CSV data
            df = pd.read_csv(path_file)
            
            if 'x' not in df.columns or 'y' not in df.columns:
                raise ValueError("CSV file must contain 'x' and 'y' columns")
            
            # Extract path points
            path_points = []
            for i, row in df.iterrows():
                point = Point()
                point.x = float(row['x'])
                point.y = float(row['y'])
                point.z = 1.0  # Assuming 2D path, floating in the air
                path_points.append(point)
            
            rospy.loginfo(f"Successfully loaded {len(path_points)} path points")
            return path_points
            
        except Exception as e:
            rospy.logerr(f"Failed to load path: {e}")
            return []

    def publish_path(self):
        """Publish path points."""
        for point in self.path_points:
            self.path_pub.publish(point)
            rospy.sleep(0.01)  # Small delay to ensure messages are received


if __name__ == '__main__':
    try:
        service = PathService()
        rospy.spin()
    except rospy.ROSInterruptException:
        rospy.loginfo("Path Service shutting down")

#!/usr/bin/env python3
"""
Path Loader Node
Loads a path from CSV file and publishes it as a nav_msgs/Path message.
Loads once at startup and publishes periodically for the frenet planner.
"""

import rospy
import pandas as pd
import numpy as np
from std_msgs.msg import Header
from nav_msgs.msg import Path
from geometry_msgs.msg import Point, PoseStamped
import os
import math


class PathLoader:
    def __init__(self):
        rospy.init_node('path_loader', anonymous=True)
        
        # Parameters
        self.path_file = rospy.get_param('~path_file', 
                                        '$(find pathplanner)/paths/octo_based/smoothed_v1.csv')
        self.frame_id = rospy.get_param('~frame_id', 'world')
        self.filter_distance = rospy.get_param('~filter_distance', 0.1)  # Minimum distance between points
        
        # Publishers (using latch=True to ensure late subscribers receive the message)
        self.path_pub = rospy.Publisher('/planner_adapter/path/global_full_path', Path, queue_size=1, latch=True)
        
        # Load path data
        self.path_points = self.load_path()
        
        # Filter path points to reduce density
        self.path_points = self.filter_path_points(self.path_points)
        
        # Create Path message
        self.path_msg = self.create_path_message()
        
        # Publish path once immediately
        self.publish_path_once()
        
        rospy.loginfo("Path Loader initialized")
        rospy.loginfo(f"Loaded and filtered to {len(self.path_points)} path points")
        rospy.loginfo(f"Published Path once on topic: /planner_adapter/path/global_full_path")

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
            for _, row in df.iterrows():
                point = Point()
                point.x = float(row['x'])
                point.y = float(row['y'])
                point.z = 1.0  # Assuming 2D path
                path_points.append(point)
            
            rospy.loginfo(f"Successfully loaded {len(path_points)} path points")
            return path_points
            
        except Exception as e:
            rospy.logerr(f"Failed to load path: {e}")
            return []

    def filter_path_points(self, path_points):
        """Filter path points to maintain minimum distance between consecutive points."""
        if len(path_points) <= 2:
            return path_points  # Keep as is if too few points
        
        filtered_points = []
        filtered_points.append(path_points[0])  # Always keep first point
        
        last_kept_point = path_points[0]
        
        for i in range(1, len(path_points) - 1):  # Skip first and last point
            current_point = path_points[i]
            
            # Calculate distance from last kept point
            dx = current_point.x - last_kept_point.x
            dy = current_point.y - last_kept_point.y
            distance = math.sqrt(dx*dx + dy*dy)
            
            # Keep point if it's far enough from the last kept point
            if distance >= self.filter_distance:
                filtered_points.append(current_point)
                last_kept_point = current_point
        
        # Always keep the last point
        filtered_points.append(path_points[-1])
        
        rospy.loginfo(f"Filtered path from {len(path_points)} to {len(filtered_points)} points (min distance: {self.filter_distance}m)")
        return filtered_points

    def create_path_message(self):
        """Create nav_msgs/Path message from path points for frenet planner."""
        path_msg = Path()
        path_msg.header.frame_id = self.frame_id
        path_msg.header.stamp = rospy.Time.now()
        
        if len(self.path_points) == 0:
            return path_msg
        
        # Convert path points to PoseStamped messages
        for i, point in enumerate(self.path_points):
            pose_stamped = PoseStamped()
            pose_stamped.header.frame_id = self.frame_id
            pose_stamped.header.stamp = rospy.Time.now()
            pose_stamped.pose.position.x = point.x
            pose_stamped.pose.position.y = point.y
            pose_stamped.pose.position.z = 0.0  # Keep z at 0 for 2D planning
            
            # Calculate orientation based on path direction
            if i < len(self.path_points) - 1:
                next_point = self.path_points[i + 1]
                dx = next_point.x - point.x
                dy = next_point.y - point.y
                yaw = math.atan2(dy, dx)
                
                # Convert yaw to quaternion
                pose_stamped.pose.orientation.z = math.sin(yaw / 2.0)
                pose_stamped.pose.orientation.w = math.cos(yaw / 2.0)
            else:
                # For the last point, use the previous point's orientation
                if len(path_msg.poses) > 0:
                    pose_stamped.pose.orientation = path_msg.poses[-1].pose.orientation
                else:
                    pose_stamped.pose.orientation.w = 1.0
            
            path_msg.poses.append(pose_stamped)
        
        return path_msg

    def publish_path_once(self):
        """Publish the Path message once."""
        if len(self.path_msg.poses) > 0:
            # Update timestamp for path message
            current_time = rospy.Time.now()
            self.path_msg.header.stamp = current_time
            for pose in self.path_msg.poses:
                pose.header.stamp = current_time
            
            # Publish Path message for frenet planner
            self.path_pub.publish(self.path_msg)
            rospy.loginfo(f"Published Path with {len(self.path_msg.poses)} poses")
        else:
            rospy.logwarn("No path poses to publish")

    def publish_path(self, event):
        """Publish the Path message (deprecated - kept for compatibility)."""
        self.publish_path_once()

    def get_path_points(self):
        """Get the loaded path points (for future use by other nodes)."""
        return self.path_points


if __name__ == '__main__':
    try:
        loader = PathLoader()
        rospy.spin()
    except rospy.ROSInterruptException:
        rospy.loginfo("Path Loader shutting down")

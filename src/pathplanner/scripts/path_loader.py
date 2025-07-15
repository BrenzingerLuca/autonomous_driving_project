#!/usr/bin/env python3
"""
Path Loader Node
Loads a path from CSV file and publishes it as a MarkerArray for visualization.
Loads once at startup and publishes periodically for RViz display.
"""

import rospy
import pandas as pd
import numpy as np
from std_msgs.msg import Header
from visualization_msgs.msg import MarkerArray, Marker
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
        self.publish_rate = rospy.get_param('~publish_rate', 1.0)  # Hz for MarkerArray publishing
        self.marker_scale = rospy.get_param('~marker_scale', 0.2)  # Size of path markers
        self.line_width = rospy.get_param('~line_width', 0.1)  # Width of path line
        
        # Publishers
        self.marker_pub = rospy.Publisher('/path_markers', MarkerArray, queue_size=1, latch=True)
        self.path_pub = rospy.Publisher('/planning/global_path', Path, queue_size=1, latch=True)
        
        # Load path data
        self.path_points = self.load_path()
        
        # Create MarkerArray and Path messages
        self.marker_array = self.create_marker_array()
        self.path_msg = self.create_path_message()
        
        # Timer for publishing MarkerArray (for RViz visualization)
        self.timer = rospy.Timer(rospy.Duration(1.0 / self.publish_rate), self.publish_markers)
        
        rospy.loginfo("Path Loader initialized")
        rospy.loginfo(f"Loaded {len(self.path_points)} path points")
        rospy.loginfo(f"Publishing MarkerArray on topic: /path_markers")
        rospy.loginfo(f"Publishing Path on topic: /planning/global_path")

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

    def create_marker_array(self):
        """Create MarkerArray from path points."""
        marker_array = MarkerArray()
        
        if len(self.path_points) == 0:
            return marker_array
        
        # Create line strip marker for the path
        line_marker = Marker()
        line_marker.header.frame_id = self.frame_id
        line_marker.header.stamp = rospy.Time.now()
        line_marker.ns = "path_line"
        line_marker.id = 0
        line_marker.type = Marker.LINE_STRIP
        line_marker.action = Marker.ADD
        
        # Line properties
        line_marker.scale.x = self.line_width  # Line width
        line_marker.color.r = 0.0
        line_marker.color.g = 1.0
        line_marker.color.b = 0.0
        line_marker.color.a = 1.0
        
        # Add all points to the line
        line_marker.points = self.path_points
        
        marker_array.markers.append(line_marker)
        
        # Create sphere markers for waypoints (every 10th point to avoid clutter)
        step = max(1, len(self.path_points) // 50)  # Show max 50 waypoint markers
        for i in range(0, len(self.path_points), step):
            waypoint_marker = Marker()
            waypoint_marker.header.frame_id = self.frame_id
            waypoint_marker.header.stamp = rospy.Time.now()
            waypoint_marker.ns = "waypoints"
            waypoint_marker.id = i
            waypoint_marker.type = Marker.SPHERE
            waypoint_marker.action = Marker.ADD
            
            # Position
            waypoint_marker.pose.position = self.path_points[i]
            waypoint_marker.pose.orientation.w = 1.0
            
            # Scale
            waypoint_marker.scale.x = self.marker_scale
            waypoint_marker.scale.y = self.marker_scale
            waypoint_marker.scale.z = self.marker_scale
            
            # Color (different for start, end, and middle points)
            if i == 0:  # Start point - red
                waypoint_marker.color.r = 1.0
                waypoint_marker.color.g = 0.0
                waypoint_marker.color.b = 0.0
            elif i >= len(self.path_points) - step:  # End point - blue
                waypoint_marker.color.r = 0.0
                waypoint_marker.color.g = 0.0
                waypoint_marker.color.b = 1.0
            else:  # Middle points - yellow
                waypoint_marker.color.r = 1.0
                waypoint_marker.color.g = 1.0
                waypoint_marker.color.b = 0.0
            
            waypoint_marker.color.a = 1.0
            
            marker_array.markers.append(waypoint_marker)
        
        # Create start and end text markers
        if len(self.path_points) > 0:
            # Start text
            start_text = Marker()
            start_text.header.frame_id = self.frame_id
            start_text.header.stamp = rospy.Time.now()
            start_text.ns = "path_labels"
            start_text.id = 0
            start_text.type = Marker.TEXT_VIEW_FACING
            start_text.action = Marker.ADD
            start_text.pose.position = self.path_points[0]
            start_text.pose.position.z = 0.5  # Slightly above the path
            start_text.pose.orientation.w = 1.0
            start_text.scale.z = 0.5  # Text size
            start_text.color.r = 1.0
            start_text.color.g = 1.0
            start_text.color.b = 1.0
            start_text.color.a = 1.0
            start_text.text = "START"
            marker_array.markers.append(start_text)
            
            # End text
            end_text = Marker()
            end_text.header.frame_id = self.frame_id
            end_text.header.stamp = rospy.Time.now()
            end_text.ns = "path_labels"
            end_text.id = 1
            end_text.type = Marker.TEXT_VIEW_FACING
            end_text.action = Marker.ADD
            end_text.pose.position = self.path_points[-1]
            end_text.pose.position.z = 0.5  # Slightly above the path
            end_text.pose.orientation.w = 1.0
            end_text.scale.z = 0.5  # Text size
            end_text.color.r = 1.0
            end_text.color.g = 1.0
            end_text.color.b = 1.0
            end_text.color.a = 1.0
            end_text.text = "END"
            marker_array.markers.append(end_text)
        
        return marker_array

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

    def publish_markers(self, event):
        """Publish the MarkerArray and Path messages."""
        if len(self.marker_array.markers) > 0:
            # Update timestamps
            current_time = rospy.Time.now()
            for marker in self.marker_array.markers:
                marker.header.stamp = current_time
            
            # Publish MarkerArray for visualization
            self.marker_pub.publish(self.marker_array)
            rospy.logdebug(f"Published MarkerArray with {len(self.marker_array.markers)} markers")
        
        if len(self.path_msg.poses) > 0:
            # Update timestamp for path message
            current_time = rospy.Time.now()
            self.path_msg.header.stamp = current_time
            for pose in self.path_msg.poses:
                pose.header.stamp = current_time
            
            # Publish Path message for frenet planner
            self.path_pub.publish(self.path_msg)
            rospy.logdebug(f"Published Path with {len(self.path_msg.poses)} poses")

    def get_path_points(self):
        """Get the loaded path points (for future use by other nodes)."""
        return self.path_points


if __name__ == '__main__':
    try:
        loader = PathLoader()
        rospy.spin()
    except rospy.ROSInterruptException:
        rospy.loginfo("Path Loader shutting down")

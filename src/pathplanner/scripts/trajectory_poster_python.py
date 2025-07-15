#!/usr/bin/env python3
"""
Trajectory Poster (Python)
Publishes trajectory from CSV file as FrenetTrajectory messages.
"""

import rospy
import pandas as pd
import numpy as np
from std_msgs.msg import Header
from pathplanner.msg import FrenetTrajectory, TrajectoryPoint
import os
import math


class TrajectoryPosterPython:
    def __init__(self):
        rospy.init_node('trajectory_poster_python', anonymous=True)
        #/home/maxi/team23_i2ros_2025/trajectories/custom_trajectory/my_trajectory.csv
        # Parameters
        self.trajectory_file = rospy.get_param('~trajectory_file', 
                                             '$(find pathplanner)/../../trajectories/custom_trajectory/original.csv')
        self.publish_rate = rospy.get_param('~publish_rate', 1.0)  # Hz
        self.target_velocity = rospy.get_param('~target_velocity', 5.0)  # m/s
        self.frame_id = rospy.get_param('~frame_id', 'world')
        
        # Publisher
        self.trajectory_pub = rospy.Publisher('/trajectory', FrenetTrajectory, queue_size=1, latch=True)
        
        # Load and process trajectory
        self.trajectory = self.load_trajectory()
        
        # Timer for publishing
        self.timer = rospy.Timer(rospy.Duration(1.0 / self.publish_rate), self.publish_trajectory)
        
        rospy.loginfo("Trajectory Poster (Python) initialized")
        rospy.loginfo(f"Loaded {len(self.trajectory.points)} trajectory points")
        rospy.loginfo(f"Publishing at {self.publish_rate} Hz on topic: /trajectory")

    def load_trajectory(self):
        """Load trajectory from CSV file and convert to FrenetTrajectory message."""
        try:
            # Resolve ROS package path
            trajectory_file = self.trajectory_file.replace('$(find pathplanner)', 
                                                         rospy.get_param('/pathplanner_package_path', 
                                                                       os.path.expanduser('~/catkin_ws/src/pathplanner')))
            
            # If path is still relative, make it absolute
            if not os.path.isabs(trajectory_file):
                # Try relative to current working directory
                trajectory_file = os.path.join(os.getcwd(), trajectory_file)
            
            rospy.loginfo(f"Loading trajectory from: {trajectory_file}")
            
            # Load CSV data
            df = pd.read_csv(trajectory_file)
            
            if 'x' not in df.columns or 'y' not in df.columns:
                raise ValueError("CSV file must contain 'x' and 'y' columns")
            
            # Create trajectory message
            trajectory_msg = FrenetTrajectory()
            trajectory_msg.header = Header()
            trajectory_msg.header.frame_id = self.frame_id
            trajectory_msg.header.stamp = rospy.Time.now()
            
            # Convert to trajectory points
            for i, row in df.iterrows():
                point = TrajectoryPoint()
                
                # Time (assuming constant velocity)
                if i == 0:
                    point.t = 0.0
                    cumulative_distance = 0.0
                else:
                    dx = row['x'] - df.iloc[i-1]['x']
                    dy = row['y'] - df.iloc[i-1]['y']
                    distance = math.sqrt(dx*dx + dy*dy)
                    cumulative_distance += distance
                    point.t = cumulative_distance / self.target_velocity
                
                # Position
                point.x = float(row['x'])
                point.y = float(row['y'])
                
                # Heading (calculate from next point, or use previous for last point)
                if i < len(df) - 1:
                    dx = df.iloc[i+1]['x'] - row['x']
                    dy = df.iloc[i+1]['y'] - row['y']
                    point.theta = math.atan2(dy, dx)
                else:
                    # Use previous heading for last point
                    if len(trajectory_msg.points) > 0:
                        point.theta = trajectory_msg.points[-1].theta
                    else:
                        point.theta = 0.0
                
                # Velocity (constant for simplicity)
                point.v = self.target_velocity
                
                # Acceleration (zero for constant velocity)
                point.a = 0.0
                
                # Curvature (calculate from neighboring points)
                if i > 0 and i < len(df) - 1:
                    # Simple curvature calculation using three points
                    x0, y0 = df.iloc[i-1]['x'], df.iloc[i-1]['y']
                    x1, y1 = row['x'], row['y']
                    x2, y2 = df.iloc[i+1]['x'], df.iloc[i+1]['y']
                    
                    # Calculate curvature using the formula for three points
                    area = 0.5 * abs((x2 - x0) * (y1 - y0) - (x1 - x0) * (y2 - y0))
                    side_a = math.sqrt((x1 - x0)**2 + (y1 - y0)**2)
                    side_b = math.sqrt((x2 - x1)**2 + (y2 - y1)**2)
                    side_c = math.sqrt((x2 - x0)**2 + (y2 - y0)**2)
                    
                    if side_a * side_b * side_c > 1e-6:
                        point.kappa = 4 * area / (side_a * side_b * side_c)
                    else:
                        point.kappa = 0.0
                else:
                    point.kappa = 0.0
                
                trajectory_msg.points.append(point)
            
            rospy.loginfo(f"Successfully loaded trajectory with {len(trajectory_msg.points)} points")
            rospy.loginfo(f"Total trajectory time: {trajectory_msg.points[-1].t:.2f} seconds")
            
            return trajectory_msg
            
        except Exception as e:
            rospy.logerr(f"Failed to load trajectory: {e}")
            # Return empty trajectory
            trajectory_msg = FrenetTrajectory()
            trajectory_msg.header = Header()
            trajectory_msg.header.frame_id = self.frame_id
            return trajectory_msg

    def publish_trajectory(self, event):
        """Publish the trajectory message."""
        if len(self.trajectory.points) > 0:
            # Update timestamp
            self.trajectory.header.stamp = rospy.Time.now()
            self.trajectory_pub.publish(self.trajectory)
            rospy.logdebug(f"Published trajectory with {len(self.trajectory.points)} points")


if __name__ == '__main__':
    try:
        poster = TrajectoryPosterPython()
        rospy.spin()
    except rospy.ROSInterruptException:
        rospy.loginfo("Trajectory Poster (Python) shutting down")

#!/usr/bin/env python3
"""
Frenet Planner Adapter Node
Adapts Team23 system to work with frenet_optimal_planner by:
1. Converting car position to odometry 
2. Converting detected objects to Autoware format
3. Providing reference path to frenet planner
4. Converting frenet output to car commands
"""

import rospy
import tf2_ros
import tf2_geometry_msgs
import numpy as np
from nav_msgs.msg import Odometry, Path, OccupancyGrid
from geometry_msgs.msg import PoseStamped, Twist, TwistStamped, Point
from autoware_msgs.msg import DetectedObjectArray, DetectedObject, VehicleCmd
from perception.msg import BoundingBoxes, Car
from std_msgs.msg import Float32MultiArray
from simulation.msg import VehicleControl
from visualization_msgs.msg import MarkerArray, Marker
import math
import pandas as pd
import os


class FrenetPlannerAdapter:
    def __init__(self):
        rospy.init_node('frenet_planner_adapter', anonymous=True)
        
        # TF2 tools
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        
        # Parameters
        self.frame_id = rospy.get_param('~frame_id', 'world')
        self.vehicle_width = rospy.get_param('~vehicle_width', 2.0)
        self.vehicle_length = rospy.get_param('~vehicle_length', 4.0)
        self.path_segment_length = rospy.get_param('~path_segment_length', 500)
        
        # Publishers for frenet planner inputs
        self.odom_pub = rospy.Publisher('/planner_adapter/true_odom', Odometry, queue_size=10)
        self.obstacles_pub = rospy.Publisher('/planner_adapter/obstacles/objects', DetectedObjectArray, queue_size=10)
        self.global_segment_path_pub = rospy.Publisher('/planner_adapter/path/global_segment_path', Path, queue_size=10)
        
        # Publisher for obstacle visualization
        self.obstacle_markers_pub = rospy.Publisher('/planner_adapter/obstacles/visualization', MarkerArray, queue_size=10)
        
        # State variables - INITIALIZE BEFORE SUBSCRIBERS
        self.current_pose = None
        self.current_twist = None
        self.reference_path = None
        self.current_path_idx = 0  # Track current position along path
        self.occupancy_grid = None  # Store the latest occupancy grid
        self.grid_obstacles = []  # Cache processed grid obstacles
        self.static_grid_obstacles = []  # Pre-processed static obstacles
        self.grid_processed = False  # Flag to track if static map was processed
        self.detected_cars = {}  # Store detected cars {car_id: {x, y, speed, timestamp, dir_x, dir_y}}
        
        # Parameters for grid processing
        self.grid_obstacle_threshold = rospy.get_param('~grid_obstacle_threshold', 50)  # Higher threshold = fewer obstacles
        self.grid_sample_rate = rospy.get_param('~grid_sample_rate', 3)  # Sample every N pixels
        self.grid_search_radius = rospy.get_param('~grid_search_radius', 50.0)  # Search radius for nearby obstacles
            
        # Subscribers to your system
        self.global_path_sub = rospy.Subscriber('/planner_adapter/path/global_full_path', Path, self.global_path_callback)
        self.pose_sub = rospy.Subscriber('/Unity_ROS_message_Rx/OurCar/CoM/pose', PoseStamped, self.pose_callback)
        self.twist_sub = rospy.Subscriber('/Unity_ROS_message_Rx/OurCar/CoM/twist', TwistStamped, self.twist_callback)
        self.car_positions_sub = rospy.Subscriber('/perception/car_position_detector/car_positions', Car, self.car_positions_callback)
        self.map_sub = rospy.Subscriber('/map_los_filtered', OccupancyGrid, self.map_callback)
        
        # Subscribers from frenet planner outputs
        self.frenet_cmd_sub = rospy.Subscriber('/planner_frenet/vehicle_command', VehicleCmd, self.frenet_cmd_callback)

        # Publishers for your system outputs
        self.car_cmd_pub = rospy.Publisher('/car_command', VehicleControl, queue_size=10)
        
        # Timer for publishing odometry (grid processing only when car moves)
        self.timer = rospy.Timer(rospy.Duration(0.1), self.publish_odometry)
        
        # Timer for publishing obstacles regularly, even when no cars are detected
        self.obstacle_timer = rospy.Timer(rospy.Duration(0.5), self.timer_publish_obstacles)
        
        rospy.loginfo("Frenet Planner Adapter initialized")
        rospy.loginfo("Waiting for reference path and occupancy grid...")
        rospy.loginfo("Status: Path={}, Map={}".format(
            "✓" if self.reference_path else "✗", 
            "✓" if self.occupancy_grid else "✗"
        ))

    def global_path_callback(self, msg):
        """Receive reference path from path_loader."""
        self.reference_path = msg
        self.current_path_idx = 0  # Reset path index when new path is received
        rospy.loginfo(f"Received reference path with {len(msg.poses)} poses")
        rospy.loginfo("Status: Path=✓, Map={}".format("✓" if self.occupancy_grid else "✗"))
        
        # If we already have a map but haven't processed it, do it now
        if self.occupancy_grid is not None and not self.grid_processed:
            rospy.loginfo("Processing occupancy grid...")
            self.process_static_occupancy_grid()
            self.grid_processed = True
            rospy.loginfo(f"Static map processed: {len(self.static_grid_obstacles)} total obstacles found")

    def pose_callback(self, msg):
        """Store current pose for odometry publishing."""
        self.current_pose = msg

    def twist_callback(self, msg):
        """Store current twist for odometry publishing."""
        self.current_twist = msg.twist  # Extract twist from TwistStamped

    def publish_odometry(self, event):
        """Publish odometry message from current pose and twist."""
        if self.current_pose is None or self.current_twist is None:
            return
            
        odom = Odometry()
        odom.header.frame_id = self.frame_id
        odom.header.stamp = rospy.Time.now()
        odom.child_frame_id = "base_link"
        
        # Copy pose
        odom.pose.pose = self.current_pose.pose
        
        # Copy twist
        odom.twist.twist = self.current_twist
        
        self.odom_pub.publish(odom)
        
        self.publish_path_segment()

    def publish_path_segment(self):
        """Publish a segment of the reference path ahead of current position."""
        if self.reference_path is None or self.current_pose is None:
            return
            
        current_x = self.current_pose.pose.position.x
        current_y = self.current_pose.pose.position.y
        
        # Find closest point on path within a limited search range
        min_distance = float('inf')
        closest_idx = self.current_path_idx
        
        # Search from last 200 points to next 500 points around current index
        search_start = max(0, self.current_path_idx - 200)
        search_end = min(len(self.reference_path.poses), self.current_path_idx + 500)
        
        for i in range(search_start, search_end):
            pose = self.reference_path.poses[i]
            dx = pose.pose.position.x - current_x
            dy = pose.pose.position.y - current_y
            distance = math.sqrt(dx*dx + dy*dy)
            
            if distance < min_distance:
                min_distance = distance
                closest_idx = i
        
        # Update current path index
        self.current_path_idx = closest_idx
        
        # Create path segment (next points ahead)
        segment_length = self.path_segment_length
        start_idx = closest_idx
        end_idx = min(start_idx + segment_length, len(self.reference_path.poses))
        
        # Ensure we have enough points ahead
        if end_idx - start_idx < 10:
            rospy.logwarn_throttle(5, "Approaching end of reference path")
            return
        
        path_segment = Path()
        path_segment.header = self.reference_path.header
        path_segment.header.stamp = rospy.Time.now()
        path_segment.poses = self.reference_path.poses[start_idx:end_idx]
        
        if len(path_segment.poses) > 0:
            self.global_segment_path_pub.publish(path_segment)
            rospy.logdebug(f"Published path segment: {len(path_segment.poses)} points from index {start_idx}, distance to closest: {min_distance:.2f}m")

    def map_callback(self, msg):
        """Process static occupancy grid once and extract all obstacle points."""
        if self.grid_processed:
            return  # Static map already processed
            
        self.occupancy_grid = msg
        rospy.loginfo(f"Received occupancy grid: {msg.info.width}x{msg.info.height}, resolution: {msg.info.resolution}m/pixel")
        rospy.loginfo("Status: Path={}, Map=✓".format("✓" if self.reference_path else "✗"))
        
        # If we have the reference path, process immediately
        if self.reference_path is not None:
            rospy.loginfo("Processing occupancy grid...")
            self.process_static_occupancy_grid()
            self.grid_processed = True
            rospy.loginfo(f"Static map processed: {len(self.static_grid_obstacles)} total obstacles found")
        else:
            rospy.loginfo("Occupancy grid received, waiting for reference path before processing...")

    def update_grid_obstacles(self, event):
        """Timer callback to update grid obstacles."""
        if self.occupancy_grid is not None:
            self.process_occupancy_grid()

    def process_static_occupancy_grid(self):
        """Process the entire static occupancy grid once and extract all obstacles."""
        if self.occupancy_grid is None:
            return
            
        grid = self.occupancy_grid
        
        # Grid properties
        resolution = grid.info.resolution  # meters per pixel
        origin_x = grid.info.origin.position.x
        origin_y = grid.info.origin.position.y
        width = grid.info.width
        height = grid.info.height
        
        # Extract all obstacles from grid
        all_obstacles = []
        # rospy.loginfo("Extracting obstacles from occupancy grid...")
        
        for y in range(0, height, self.grid_sample_rate):
            for x in range(0, width, self.grid_sample_rate):
                # Get occupancy probability (0-100, -1=unknown)
                idx = y * width + x
                if idx < len(grid.data):
                    occupancy = grid.data[idx]
                    
                    # Check if it's an obstacle (black pixel = high occupancy)
                    if occupancy >= self.grid_obstacle_threshold:
                        # Convert grid coordinates to world coordinates
                        world_x = origin_x + x * resolution
                        world_y = origin_y + y * resolution
                        all_obstacles.append((world_x, world_y))
        
        # rospy.loginfo(f"Found {len(all_obstacles)} total obstacles in occupancy grid")
        self.static_grid_obstacles = all_obstacles

    def get_nearby_grid_obstacles(self):
        """Get grid obstacles within search radius of current vehicle position."""
        if self.current_pose is None or not self.static_grid_obstacles:
            return []
            
        car_x = self.current_pose.pose.position.x
        car_y = self.current_pose.pose.position.y
        
        nearby_obstacles = []
        search_radius_sq = self.grid_search_radius ** 2  # Use squared distance for efficiency
        
        for obs_x, obs_y in self.static_grid_obstacles:
            # Calculate squared distance to avoid sqrt computation
            dist_sq = (obs_x - car_x)**2 + (obs_y - car_y)**2
            if dist_sq <= search_radius_sq:
                nearby_obstacles.append((obs_x, obs_y))
        
        return nearby_obstacles

    def timer_publish_obstacles(self, event):
        """Timer callback to regularly publish obstacles, even when no cars are detected."""
        self.publish_combined_obstacles()

    def car_positions_callback(self, msg):
        """Process car positions from perception module using Car.msg format."""
        # Each car is assumed to be a 2m x 2m rectangle
        
        car_id = msg.id
        x = msg.x_global
        y = msg.y_global
        dir_x = msg.direction_x
        dir_y = msg.direction_y
        speed = msg.speed
        confidence = msg.confidence
        timestamp = rospy.Time.now()
        
        # Only process cars with sufficient confidence
        if confidence > 0.3:  # Adjust threshold as needed
            # Store car information as a dictionary
            self.detected_cars[car_id] = {
                'x': x,
                'y': y,
                'speed': speed,
                'timestamp': timestamp,
                'dir_x': dir_x,
                'dir_y': dir_y
            }
            
            # Clean up old car detections (older than 0.5 seconds)
            current_time = rospy.Time.now()
            expired_cars = []
            for cid, car_data in self.detected_cars.items():
                if (current_time - car_data['timestamp']).to_sec() >= 0.5:
                    expired_cars.append(cid)
            
            for cid in expired_cars:
                del self.detected_cars[cid]
            
            # No need to explicitly call publish_combined_obstacles here
            # as it will be called regularly by the timer

    def publish_combined_obstacles(self, bounding_boxes=None, car_positions=None):
        """Combine all obstacle sources and publish to frenet planner."""
        detected_objects = DetectedObjectArray()
        detected_objects.header.frame_id = self.frame_id
        detected_objects.header.stamp = rospy.Time.now()
        
        obstacle_id = 0
        
        # 1. Add nearby grid-based obstacles (from static map)
        nearby_grid_obstacles = self.get_nearby_grid_obstacles()
        for x, y in nearby_grid_obstacles:
            detected_obj = DetectedObject()
            detected_obj.header.frame_id = self.frame_id
            detected_obj.header.stamp = rospy.Time.now()
            detected_obj.id = obstacle_id
            detected_obj.label = "static_obstacle"
            detected_obj.score = 1.0
            
            # Set position
            detected_obj.pose.position.x = x
            detected_obj.pose.position.y = y
            detected_obj.pose.position.z = 0.0
            detected_obj.pose.orientation.w = 1.0
            
            # Set small dimensions for grid obstacles (0.2m resolution)
            detected_obj.dimensions.x = 0.3  # Slightly larger than grid resolution
            detected_obj.dimensions.y = 0.3
            detected_obj.dimensions.z = 1.0
            
            # Stationary
            detected_obj.velocity.linear.x = 0.0
            detected_obj.velocity.linear.y = 0.0
            detected_obj.velocity.linear.z = 0.0
            
            detected_objects.objects.append(detected_obj)
            obstacle_id += 1
        
        # 2. Add detected cars from Car.msg format
        current_time = rospy.Time.now()
        for car_id, car_data in self.detected_cars.items():
            # Skip expired cars (shouldn't happen due to cleanup, but safety check)
            if (current_time - car_data['timestamp']).to_sec() > 2.0:
                continue
                
            detected_obj = DetectedObject()
            detected_obj.header.frame_id = self.frame_id
            detected_obj.header.stamp = rospy.Time.now()
            detected_obj.id = obstacle_id
            detected_obj.label = "car"
            detected_obj.score = 1.0
            
            # Set position
            detected_obj.pose.position.x = car_data['x']
            detected_obj.pose.position.y = car_data['y']
            detected_obj.pose.position.z = 0.0
            detected_obj.pose.orientation.w = 1.0
            
            # Set dimensions - assume 2m x 2m rectangle for all cars
            detected_obj.dimensions.x = 2.0
            detected_obj.dimensions.y = 2.0
            detected_obj.dimensions.z = 1.5
            
            # Set velocity using speed and direction
            detected_obj.velocity.linear.x = car_data['speed'] * car_data['dir_x'] if car_data['dir_x'] else car_data['speed']
            detected_obj.velocity.linear.y = car_data['speed'] * car_data['dir_y'] if car_data['dir_y'] else 0.0
            detected_obj.velocity.linear.z = 0.0
            
            detected_objects.objects.append(detected_obj)
            obstacle_id += 1
        
        # Publish combined obstacles
        self.obstacles_pub.publish(detected_objects)
        
        # Publish visualization markers
        self.publish_obstacle_markers(detected_objects)
        
        rospy.loginfo_throttle(5, f"Published {len(detected_objects.objects)} obstacles: "
                      f"{len(nearby_grid_obstacles)} static, "
                      f"{len(self.detected_cars)} detected cars, "
                      f"{1 if bounding_boxes and len(bounding_boxes.data) > 0 else 0} legacy detected, "
                      f"{len(car_positions.data)//2 if car_positions else 0} legacy cars")

    def publish_obstacle_markers(self, detected_objects):
        """Publish visualization markers for obstacles."""
        marker_array = MarkerArray()
        
        for i, obj in enumerate(detected_objects.objects):
            marker = Marker()
            marker.header.frame_id = self.frame_id
            marker.header.stamp = rospy.Time.now()
            marker.ns = f"obstacle_{obj.label}"
            marker.id = i
            marker.type = Marker.CUBE
            marker.action = Marker.ADD
            
            # Position
            marker.pose = obj.pose
            
            # Dimensions
            marker.scale.x = obj.dimensions.x
            marker.scale.y = obj.dimensions.y
            marker.scale.z = obj.dimensions.z
            
            # Color based on obstacle type
            if obj.label == "static_obstacle":
                marker.color.r = 0.8
                marker.color.g = 0.2
                marker.color.b = 0.2
                marker.color.a = 0.7
            elif obj.label == "car":
                marker.color.r = 0.2
                marker.color.g = 0.2
                marker.color.b = 0.8
                marker.color.a = 0.8
            else:  # detected_obstacle
                marker.color.r = 0.8
                marker.color.g = 0.8
                marker.color.b = 0.2
                marker.color.a = 0.8
            
            marker.lifetime = rospy.Duration(1.0)  # 1 second lifetime
            marker_array.markers.append(marker)
        
        # Add a delete marker to clear old obstacles
        delete_marker = Marker()
        delete_marker.action = Marker.DELETEALL
        marker_array.markers.append(delete_marker)
        
        self.obstacle_markers_pub.publish(marker_array)

    def frenet_cmd_callback(self, msg):
        """Convert frenet planner VehicleCmd to VehicleControl for your car."""
        # Convert autoware_msgs/VehicleCmd to simulation/VehicleControl
        car_cmd = VehicleControl()
        
        # Extract velocity and steering from VehicleCmd
        # VehicleCmd has ctrl_cmd field with linear_velocity and steering_angle
        if hasattr(msg, 'ctrl_cmd'):
            # Convert velocity to throttle (simplified)
            velocity = msg.ctrl_cmd.linear_velocity
            if velocity > 0:
                car_cmd.Throttle = min(velocity / 10.0, 1.0)  # Normalize to [0,1]
                car_cmd.Brake = 0.0
            else:
                car_cmd.Throttle = 0.0
                car_cmd.Brake = min(abs(velocity) / 10.0, 1.0)  # Normalize to [0,1]
            
            # Convert steering angle (already in radians, normalize if needed)
            car_cmd.Steering = max(-1.0, min(1.0, msg.ctrl_cmd.steering_angle / 0.5))  # Normalize to [-1,1]
        else:
            # Fallback if structure is differents
            car_cmd.Throttle = 0.0
            car_cmd.Steering = 0.0
            car_cmd.Brake = 0.0
        
        car_cmd.Reserved = 0.0
        
        self.car_cmd_pub.publish(car_cmd)
        
        rospy.logdebug(f"Forwarded frenet command: throttle={car_cmd.Throttle:.2f}, steering={car_cmd.Steering:.2f}")


if __name__ == '__main__':
    try:
        adapter = FrenetPlannerAdapter()
        rospy.spin()
    except rospy.ROSInterruptException:
        rospy.loginfo("Frenet Planner Adapter shutting down")

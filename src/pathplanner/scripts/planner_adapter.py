#!/usr/bin/env python3
"""
Planner Adapter Node
Adapts Team23 system to work with various trajectory planners by:
1. Converting car position to odometry 
2. Converting detected objects to Autoware format
3. Providing reference path to trajectory planners
4. Converting planner output to car commands
"""

import rospy
import tf2_ros
import tf2_geometry_msgs
import numpy as np
from nav_msgs.msg import Odometry, Path, OccupancyGrid
from geometry_msgs.msg import PoseStamped, Twist, TwistStamped, Point
from autoware_msgs.msg import DetectedObjectArray, DetectedObject, VehicleCmd
from perception.msg import BoundingBoxes, Car, CarArray
from std_msgs.msg import Float32MultiArray
from simulation.msg import VehicleControl
from visualization_msgs.msg import MarkerArray, Marker
import math
import pandas as pd
import threading

import os


class PlannerAdapter:
    """
    Planner adapter that connects Team23 system to ROS navigation stack.
    Includes car trajectory prediction and map overlay functionality.
    Uses los_filtered_map as a base and adds dynamic obstacles on top.
    """
    def __init__(self):
        rospy.init_node('planner_adapter', anonymous=True)
        
        # TF2 tools
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        
        # Parameters
        self.frame_id = rospy.get_param('~frame_id', 'world')
        self.vehicle_width = rospy.get_param('~vehicle_width', 2.0)
        self.vehicle_length = rospy.get_param('~vehicle_length', 4.0)
        self.path_segment_length = rospy.get_param('~path_segment_length', 100)  # Number of points in path segment to publish
        self.look_ahead_distance = rospy.get_param('~look_ahead_distance', 50.0)  # Distance ahead to set goal
        
        # Publishers for planner inputs
        self.odom_pub = rospy.Publisher('/planner_adapter/true_odom', Odometry, queue_size=10)
        self.obstacles_pub = rospy.Publisher('/planner_adapter/obstacles/objects', DetectedObjectArray, queue_size=10)
        self.global_segment_path_pub = rospy.Publisher('/planner_adapter/path/global_segment_path', Path, queue_size=10)
        self.goal_pub = rospy.Publisher('/planner_adapter/path_segment_goal', PoseStamped, queue_size=1)
        
        # Publisher for obstacle visualization
        self.obstacle_markers_pub = rospy.Publisher('/planner_adapter/obstacles/visualization', MarkerArray, queue_size=10)
        
        # Publisher for car prediction overlay map
        self.prediction_time = rospy.get_param('~prediction_time', 1.0)  # How far to predict car positions (seconds)
        self.prediction_steps = rospy.get_param('~prediction_steps', 3)  # Number of steps in prediction
        self.prediction_map_pub = rospy.Publisher('/planner_adapter/predicted_obstacles_map', OccupancyGrid, queue_size=1, latch=True)
        self.prediction_map_frame = self.frame_id  # Use the same frame_id for the prediction map
        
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
        self.detected_cars_lock = threading.Lock()  # Lock for thread safety
        
        # Parameters for grid processing
        self.grid_obstacle_threshold = rospy.get_param('~grid_obstacle_threshold', 50)  # Higher threshold = fewer obstacles
        self.grid_sample_rate = rospy.get_param('~grid_sample_rate', 3)  # Sample every N pixels
        self.grid_search_radius = rospy.get_param('~grid_search_radius', 50.0)  # Search radius for nearby obstacles
            
        # Subscribers to your system
        self.global_path_sub = rospy.Subscriber('/planner_adapter/path/global_full_path', Path, self.global_path_callback)
        self.pose_sub = rospy.Subscriber('/Unity_ROS_message_Rx/OurCar/CoM/pose', PoseStamped, self.pose_callback)
        self.twist_sub = rospy.Subscriber('/Unity_ROS_message_Rx/OurCar/CoM/twist', TwistStamped, self.twist_callback)
        self.car_positions_sub = rospy.Subscriber('/perception/car_position_detector/car_positions', CarArray, self.car_positions_callback)
        self.map_sub = rospy.Subscriber('/map_los_filtered', OccupancyGrid, self.map_callback)
        
        # Publishers for your system outputs
        self.car_cmd_pub = rospy.Publisher('/car_command', VehicleControl, queue_size=10)
        
        # Timer for publishing odometry (grid processing only when car moves)
        self.timer = rospy.Timer(rospy.Duration(0.1), self.publish_odometry)
        
        # Timer for publishing obstacles regularly, even when no cars are detected
        # self.obstacle_timer = rospy.Timer(rospy.Duration(0.5), self.timer_publish_obstacles)
        
        # Dedicated timer for publishing the prediction map at a higher rate for RViz
        self.prediction_map_timer = rospy.Timer(rospy.Duration(0.2), self.timer_publish_prediction_map)
        
        rospy.loginfo("Planner Adapter initialized")
        rospy.loginfo("Publishing prediction map to: /planner_adapter/predicted_obstacles_map")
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
            
            # Publish prediction map after processing the map
            self.publish_car_prediction_map()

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
            
            # Also publish the goal (last point in the path segment)
            goal = PoseStamped()
            goal.header = path_segment.header
            goal.pose = path_segment.poses[-1].pose
            self.goal_pub.publish(goal)
            rospy.logdebug(f"Published goal at ({goal.pose.position.x:.2f}, {goal.pose.position.y:.2f})")

    def map_callback(self, msg):
        """Process static occupancy grid once and extract all obstacle points."""
        if self.grid_processed:
            return  # Static map already processed
            
        self.occupancy_grid = msg
        rospy.loginfo(f"Received occupancy grid: {msg.info.width}x{msg.info.height}, resolution: {msg.info.resolution}m/pixel")
        rospy.loginfo(f"Map frame_id: {msg.header.frame_id}, origin: ({msg.info.origin.position.x}, {msg.info.origin.position.y})")
        rospy.loginfo("Status: Path={}, Map=✓".format("✓" if self.reference_path else "✗"))
        
        # If we have the reference path, process immediately
        if self.reference_path is not None:
            rospy.loginfo("Processing occupancy grid...")
            self.process_static_occupancy_grid()
            self.grid_processed = True
            rospy.loginfo(f"Static map processed: {len(self.static_grid_obstacles)} total obstacles found")
            
            # Publish prediction map once to ensure subscribers get it
            self.publish_car_prediction_map()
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
        
    def timer_publish_prediction_map(self, event):
        """Timer callback dedicated to publishing the prediction map."""
        # Always publish the prediction map, even if no cars are detected
        # This ensures that RViz and other subscribers always get updated data
        self.publish_car_prediction_map()

    def car_positions_callback(self, msg):
        """Process car positions from perception module using CarArray.msg format."""
        # Each car is assumed to be a 2m x 2m rectangle
        
        # Clean up old car detections (older than 0.5 seconds)
        current_time = rospy.Time.now()
        with self.detected_cars_lock:
            expired_cars = []
            for cid, car_data in self.detected_cars.items():
                if (current_time - car_data['timestamp']).to_sec() >= 2.0:
                    expired_cars.append(cid)
            for cid in expired_cars:
                del self.detected_cars[cid]
            # Process each car in the array
            for car in msg.cars:
                car_id = car.id
                confidence = car.confidence
                timestamp = rospy.Time.now()
                # Only process cars with sufficient confidence
                if confidence > 0.3:  # Adjust threshold as needed
                    # Store all car information
                    self.detected_cars[car_id] = {
                        'id': car.id,
                        'confidence': car.confidence,
                        'distance_from_ego_car': car.distance_from_ego_car,
                        'lateral_offset_from_ego_car': car.lateral_offset_from_ego_car,
                        'x': car.x_global,
                        'y': car.y_global,
                        'speed': car.speed,
                        'dir_x': car.direction_x,
                        'dir_y': car.direction_y,
                        'dir_z': car.direction_z,
                        'timestamp': timestamp
                    }
        # No need to explicitly call publish_combined_obstacles here
        # as it will be called regularly by the timer

    def publish_combined_obstacles(self):
        """Combine all obstacle sources and publish to planner."""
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
        with self.detected_cars_lock:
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
                      f"{len(self.detected_cars)} detected cars")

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
        
    def publish_car_prediction_map(self):
        """Generate and publish a map overlay with predicted car positions."""
        # Check if we have the necessary data
        if self.occupancy_grid is None:
            return
        # Create a prediction map based on the existing los_filtered map
        prediction_map = OccupancyGrid()
        prediction_map.header.stamp = rospy.Time.now()
        prediction_map.header.frame_id = self.occupancy_grid.header.frame_id  # Use same frame as original map
        # Copy the metadata from the original map
        prediction_map.info = self.occupancy_grid.info
        prediction_map.info.map_load_time = rospy.Time.now()
        # Initialize with a copy of the original map data
        prediction_map.data = list(self.occupancy_grid.data)
        # Get map properties for coordinate conversion
        resolution = prediction_map.info.resolution
        origin_x = prediction_map.info.origin.position.x
        origin_y = prediction_map.info.origin.position.y
        width = prediction_map.info.width
        # Thread-safe access to detected_cars. creating a copy to lock for less time
        # This avoids holding the lock while processing the map
        # which could block other threads like car_positions_callback
        with self.detected_cars_lock:
            detected_cars_items = list(self.detected_cars.items())

        # Add car positions and predictions to the map (if any are detected)
        if detected_cars_items:

            current_time = rospy.Time.now()
            for car_id, car_data in detected_cars_items:
                # Mark current position with highest occupancy
                self.mark_car_in_grid(prediction_map, car_data['x'], car_data['y'], 
                                    car_data['dir_x'], car_data['dir_y'],
                                    100, self.vehicle_width, self.vehicle_length)
                # Only predict for cars with sufficient speed and direction data
                if car_data['speed'] > 0.5 and (abs(car_data['dir_x']) > 0.1 or abs(car_data['dir_y']) > 0.1):
                    # Generate predicted positions
                    for step in range(1, self.prediction_steps + 1):
                        # Calculate time for this prediction step
                        t_past = (current_time - car_data['timestamp']).to_sec()
                        t_step = (step / float(self.prediction_steps)) * self.prediction_time
                        t = t_past + t_step  
                        # Predict position using constant velocity model
                        pred_x = car_data['x'] + car_data['speed'] * car_data['dir_x'] * t
                        pred_y = car_data['y'] + car_data['speed'] * car_data['dir_y'] * t
                        # Decreasing certainty as we predict further
                        occupancy = max(100, 100 - (step * 10))  # slight decrease in occupancy for each step, with a minimum of 30% # current occupancy is 100%
                        # Mark the predicted position on the map
                        self.mark_car_in_grid(prediction_map, pred_x, pred_y, 
                                            car_data['dir_x'], car_data['dir_y'],
                                            occupancy, self.vehicle_width, self.vehicle_length)
            rospy.logdebug(f"Published car prediction map with {len(detected_cars_items)} cars")
        else:
            rospy.logdebug("Published prediction map with no cars detected")
        # Publish the prediction map
        self.prediction_map_pub.publish(prediction_map)
        # Log publishing details periodically
        rospy.loginfo_throttle(10, f"Published prediction map in frame '{prediction_map.header.frame_id}' "
                              f"({prediction_map.info.width}x{prediction_map.info.height}, "
                              f"res: {prediction_map.info.resolution}m, "
                              f"cars: {len(detected_cars_items)})")
        
    def mark_car_in_grid(self, grid, x, y, dir_x, dir_y, occupancy, width, length):
        """Mark a car-sized rectangle in the grid at the specified position."""
        # Convert world coordinates to grid indices
        resolution = grid.info.resolution
        origin_x = grid.info.origin.position.x
        origin_y = grid.info.origin.position.y
        grid_width = grid.info.width
        
        # Calculate grid indices for center position
        grid_x = int((x - origin_x) / resolution)
        grid_y = int((y - origin_y) / resolution)
        
        # Calculate car dimensions in grid cells
        car_width_cells = max(1, int(width / resolution))
        car_length_cells = max(1, int(length / resolution))
        
        # Calculate the car's orientation angle
        theta = math.atan2(dir_y, dir_x) if (abs(dir_x) > 0.1 or abs(dir_y) > 0.1) else 0
        
        # Determine the area to mark
        # This is a simplified approach - a more accurate approach would rotate the car shape
        half_width = car_width_cells // 2
        half_length = car_length_cells // 2
        
        # Convert grid.data to a list if it's not already one
        if not isinstance(grid.data, list):
            grid.data = list(grid.data)
            
        # Mark a rectangle of cells around the car's position
        for dx in range(-half_length, half_length + 1):
            for dy in range(-half_width, half_width + 1):
                # Rotate the offset based on car orientation
                rot_dx = dx * math.cos(theta) - dy * math.sin(theta)
                rot_dy = dx * math.sin(theta) + dy * math.cos(theta)
                
                # Calculate grid position
                cell_x = int(grid_x + rot_dx)
                cell_y = int(grid_y + rot_dy)
                
                # Make sure the cell is within grid bounds
                if 0 <= cell_x < grid.info.width and 0 <= cell_y < grid.info.height:
                    # Calculate index in the 1D grid data array
                    index = cell_y * grid_width + cell_x
                    
                    # Only mark if the cell isn't already marked with higher occupancy
                    if index < len(grid.data) and grid.data[index] < occupancy:
                        grid.data[index] = occupancy

if __name__ == '__main__':
    try:
        adapter = PlannerAdapter()
        rospy.spin()
    except rospy.ROSInterruptException:
        rospy.loginfo("Planner Adapter shutting down")

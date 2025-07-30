#!/usr/bin/env python3

import sys
import os
# Add the current script directory to Python path
sys.path.append(os.path.dirname(os.path.abspath(__file__)))

import rospy
import numpy as np
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Path
from controller.msg import TargetSpeed
import math
import tf.transformations
from scipy import interpolate
from perception.msg import CarArray, TrafficLightArray
from controller_utils import PIDController 

class TargetPoseNode:
    def __init__(self):
        rospy.init_node('target_pose_node')

        # Parameters
        self.dt = rospy.get_param('~dt', 0.05)
        self.L = rospy.get_param('~wheelbase', 1.28)
        # Distance threshold to switch to global path after passing last point on current trajectory:
        self.target_distance_threshold = rospy.get_param('~target_distance_threshold', 0.5) 
        # max. distance to target point to discard point as infeasible and switch to global path:
        self.target_distance_limit = rospy.get_param('~target_distance_limit', 6.0)
        self.max_target_speed = rospy.get_param('~max_target_speed', 5.0)
        if not rospy.has_param('~max_target_speed'):
            rospy.set_param('~max_target_speed', self.max_target_speed)
        self.min_target_speed = rospy.get_param('~min_target_speed', 1.0)
        if not rospy.has_param('~min_target_speed'):
            rospy.set_param('~min_target_speed', self.min_target_speed)
        self.max_curvature = rospy.get_param('~max_curvature', 0.07)
        self.lookahead_distance = rospy.get_param('~lookahead_distance', 6.0)
        self.num_points = rospy.get_param('~num_points', 200)
        self.global_tck = None
        
        # ACC
        Kp_distance = rospy.get_param('~Kp_distance', 1.4)
        Ki_distance = rospy.get_param('~Ki_distance', 0.1)
        Kd_distance = rospy.get_param('~Kd_distance', 0.15)

        self.acc_target_speed = self.max_target_speed
        self.acc_lead_car_id = None

        self.acc_follow_distance = rospy.get_param('~acc_follow_distance', 8.0)

        self.distance_pid = PIDController(Kp_distance, Ki_distance, Kd_distance, self.dt, 
                                         output_limits=(self.min_target_speed, self.max_target_speed))
        
        # State
        self.pose = None
        self.current_trajectory = None
        self.global_segment_path = None
        self.cx, self.cy = [], []
        self.gx, self.gy = [], []
        self.track_completed = False
        self.last_time = rospy.Time.now()
        self.velocity = None

        self.car_array = []
        self.traffic_light_info = []

        # ROS initialization
        self.target_pose_pub = rospy.Publisher('/controller/target_pose', PoseStamped, queue_size=1)
        self.target_speed_pub = rospy.Publisher('/controller/target_speed', TargetSpeed, queue_size=1)
        rospy.Subscriber('/Unity_ROS_message_Rx/OurCar/CoM/pose', PoseStamped, self.pose_cb)
        rospy.Subscriber('/Unity_ROS_message_Rx/OurCar/CoM/twist', TwistStamped, self.velocity_cb)
        rospy.Subscriber('/move_base/TebLocalPlannerROS/local_plan', Path, self.current_trajectory_cb)
        rospy.Subscriber('/planner_adapter/path/global_segment_path', Path, self.global_segment_path_cb)
        rospy.Subscriber('/perception/car_position_detector/car_positions', CarArray, self.car_array_cb)
        rospy.Subscriber('/perception/traffic_light_estimator/traffic_light_status', TrafficLightArray, self.traffic_light_array_cb)
        self.timer = rospy.Timer(rospy.Duration(self.dt), self.update)

        rospy.loginfo("Target Pose Node with spline fitting and global path fallback initialized.")

    def pose_cb(self, msg):
        self.pose = msg

    def velocity_cb(self, msg):
        self.velocity = msg

    def current_trajectory_cb(self, msg):
        if len(msg.poses) > 3:
            self.current_trajectory = msg
            cx = np.array([p.pose.position.x for p in msg.poses])
            cy = np.array([p.pose.position.y for p in msg.poses])
            self.cx, self.cy = self.filter_distant_points(cx, cy)

    def global_segment_path_cb(self, msg):
        if (len(msg.poses) > 5) and (msg.poses is not None):
            self.global_segment_path = msg
            self.gx = np.array([p.pose.position.x for p in msg.poses])
            self.gy = np.array([p.pose.position.y for p in msg.poses])

    def car_array_cb(self, msg):
        self.car_array = msg.cars if msg.cars else []

    def traffic_light_array_cb(self, msg):
        self.traffic_light_info = msg.traffic_lights if msg.traffic_lights else []

    def get_state(self):
        """Get the current state of the vehicle from latest pose"""
        x = self.pose.pose.position.x
        y = self.pose.pose.position.y
        q = self.pose.pose.orientation
        yaw = self.quaternion_to_yaw(q)
        return {'x': x, 'y': y, 'yaw': yaw}
    
    def get_front_axle_xy(self):
        """Calculate the front axle position based on current pose and wheelbase"""
        state = self.get_state()
        fx = state['x'] + self.L * np.cos(state['yaw'])
        fy = state['y'] + self.L * np.sin(state['yaw'])
        return fx, fy

    def quaternion_to_yaw(self, q):
        _, _, yaw = tf.transformations.euler_from_quaternion([q.x, q.y, q.z, q.w])
        return yaw

    def fit_spline(self, cx, cy):
        """Fit a spline to the given x and y coordinates."""
        if len(cx) < 4:
            return None
        try:
            tck, u = interpolate.splprep([cx, cy], s=0)
            return tck
        except:
            rospy.logwarn("Failed to fit spline.")
            return None

    def get_target_from_spline(self, tck, num_points):
        """Get target point from spline based on current state."""
        u_fine = np.linspace(0, 1, num_points)
        x_fine, y_fine = interpolate.splev(u_fine, tck)
        fx, fy = self.get_front_axle_xy()
        dists = np.hypot(np.array(x_fine) - fx, np.array(y_fine) - fy)
        idx = np.argmin(dists)
        dx, dy = interpolate.splev(u_fine, tck, der=1)
        target_yaw = math.atan2(dy[idx], dx[idx])

        return x_fine[idx], y_fine[idx], target_yaw, idx, x_fine, y_fine
    
    def compute_local_curvature(self, tck, x_fine, y_fine, u_fine, lookahead_distance):
        """Compute local curvature based on spline and lookahead distance."""
        fx, fy = self.get_front_axle_xy()
        dists_from_vehicle = np.hypot(np.array(x_fine) - fx, np.array(y_fine) - fy)
        local_indices = np.where(dists_from_vehicle <= lookahead_distance)[0]
        if len(local_indices) < 3:
            return 0.0
        dx, dy = interpolate.splev(u_fine[local_indices], tck, der=1)
        ddx, ddy = interpolate.splev(u_fine[local_indices], tck, der=2)
        curvature = (dx * ddy - dy * ddx) / np.power(dx**2 + dy**2, 1.5)
        curvature = np.nan_to_num(curvature)
        return np.max(np.abs(curvature))

    def adjust_target_speed(self, curvature, max_speed, min_speed=1.0, max_curvature=0.07):
        """Speed adjustment based on curvature"""
        if curvature <= max_curvature:
            return max_speed
        
        # Exponential decay for smoother speed reduction
        decay_factor = np.exp(-4.0 * (curvature - max_curvature))
        speed = max_speed * decay_factor
        return np.clip(speed, min_speed, max_speed)
    
    def check_cars_on_trajectory(self, tck, car_trajecory_offset):
        """Check if any car is on the current trajectory."""
        if not self.car_array:
            return []
        cars_on_trajectory = []
        for cars in self.car_array:
            car_x = cars.x_global
            car_y = cars.y_global
            if tck is not None and not self.check_point_behind_vehicle(car_x, car_y): #can't use get_target_from_spline function because it is only applicable to self
                u_fine = np.linspace(0, 1, self.num_points)
                x_fine, y_fine = interpolate.splev(u_fine, tck)
                dists = np.hypot(x_fine - car_x, y_fine - car_y)
                #print(f"Car position: ({car_x:.2f}, {car_y:.2f}), Distances: {dists}")
                if np.any(dists < car_trajecory_offset):
                    cars_on_trajectory.append(cars)
        return cars_on_trajectory
    
    def acc(self, cars_on_trajectory):
        if not cars_on_trajectory:
            self.acc_target_speed = self.max_target_speed
            self.distance_pid.reset()
            return self.acc_target_speed
        
        # Find the closest car
        state = self.get_state()
        distances = np.array([np.hypot(car.x_global - state['x'], car.y_global - state['y']) for car in cars_on_trajectory])
        closest_car_idx = np.argmin(distances)
        closest_car_id = cars_on_trajectory[closest_car_idx].id
        
        if self.acc_lead_car_id is not None and closest_car_id != self.acc_lead_car_id:
            rospy.loginfo(f"Lead car changed from {self.acc_lead_car_id} to {closest_car_id}. Resetting distance PID.")
            self.distance_pid.reset()
        self.acc_lead_car_id = closest_car_id
        
        car_distance = distances[closest_car_idx]
        distance_error = car_distance - self.acc_follow_distance
        
        # PID output is the target speed directly
        target_speed = self.distance_pid.compute(distance_error)
        self.acc_target_speed = np.clip(target_speed, self.min_target_speed, self.max_target_speed)
        
        print(f"Cars on trajectory: {len(cars_on_trajectory)}, Distance: {car_distance:.2f}m, Error: {distance_error:.2f}m, Target speed: {self.acc_target_speed:.2f}m/s")
        
        return self.acc_target_speed

    def check_point_behind_vehicle(self, target_x, target_y):
        """Check if the target point is behind the vehicle's front axle."""
        state = self.get_state()
        fx, fy = self.get_front_axle_xy()
        dx = target_x - fx
        dy = target_y - fy
        front_axle_forward_vec = [np.cos(state['yaw']), np.sin(state['yaw'])]
        dist_long_front_axle = np.dot([dx, dy], front_axle_forward_vec)
        return dist_long_front_axle < -self.target_distance_threshold
    
    def publish_target_pose(self, target_x, target_y, target_yaw):
        target_pose_msg = PoseStamped()
        target_pose_msg.header.stamp = rospy.Time.now()
        target_pose_msg.header.frame_id = "world"
        target_pose_msg.pose.position.x = target_x
        target_pose_msg.pose.position.y = target_y
        target_pose_msg.pose.position.z = 0
        q = tf.transformations.quaternion_from_euler(0, 0, target_yaw)
        target_pose_msg.pose.orientation.x = q[0]
        target_pose_msg.pose.orientation.y = q[1]
        target_pose_msg.pose.orientation.z = q[2]
        target_pose_msg.pose.orientation.w = q[3]
        self.target_pose_pub.publish(target_pose_msg)

    def publish_target_speed(self, speed):
        speed_msg = TargetSpeed()
        speed_msg.speed = speed
        self.target_speed_pub.publish(speed_msg)

    def filter_distant_points(self, x_coords, y_coords, max_distance=3.0):
        if len(x_coords) < 2:
            return x_coords, y_coords
            
        filtered_x, filtered_y = [x_coords[0]], [y_coords[0]]
        
        for i in range(1, len(x_coords)):
            dist = np.hypot(x_coords[i] - filtered_x[-1], y_coords[i] - filtered_y[-1])
            if dist <= max_distance:
                filtered_x.append(x_coords[i])
                filtered_y.append(y_coords[i])
            else:
                rospy.logwarn_throttle(1.0, f"Discarding distant point: distance={dist:.2f}m > threshold={max_distance:.2f}m")
        
        return np.array(filtered_x), np.array(filtered_y)

    def update(self, event):
        if self.pose is None:
            return
        
        # if rospy.Time.now() - self.last_time > rospy.Duration(self.dt):
            # rospy.logwarn(f"control loop took longer than required. Target: {1/self.dt:.4f} Hz, Actual: {1/(rospy.Time.now() - self.last_time).to_sec():.4f} Hz")

        self.last_time = rospy.Time.now()

        state = self.get_state()
        tck = None
        target_x, target_y = None, None

        if self.current_trajectory is not None and len(self.cx) > 3:
            tck = self.fit_spline(self.cx[::4], self.cy[::4])  # downsample for spline fitting
            if tck:
                target_x, target_y, target_yaw, target_idx, x_fine, y_fine = self.get_target_from_spline(tck, self.num_points)
                # rospy.loginfo(f"Current trajectory spline fitting successful, target index: {target_idx}, total points: {len(x_fine)}")
                # Check if target is behind the vehicle
                if self.check_point_behind_vehicle(x_fine[-1], y_fine[-1]) and (target_idx >= len(x_fine)-1):
                    tck = None  # force fallback to global path
                    rospy.loginfo("Target point is behind the vehicle, switching to global segment path.")
                elif np.hypot(target_x - state['x'], target_y - state['y']) > self.target_distance_limit:
                    tck = None
                    rospy.loginfo("Switching to global segment path due to distance limit.")
            else:
                rospy.logwarn("Current trajectory spline fitting failed, switching to global segment path.")

        if tck is None and self.global_segment_path is not None and len(self.gx) > 3:
            #print(len(self.gx), len(self.gy))
            tck = self.fit_spline(self.gx[::20], self.gy[::20]) # downsample for spline fitting
            if tck:
                target_x, target_y, target_yaw, target_idx, x_fine, y_fine = self.get_target_from_spline(tck, self.num_points)
                # print(f"Point behind vehicle: {self.check_point_behind_vehicle(x_fine[-1], y_fine[-1])}, Target index: {target_idx}, Total points: {len(x_fine)}")
                self.global_tck = tck
            else:
                # rospy.logwarn("Global path spline fitting failed.")
                tck = self.global_tck  # Use previous global path if available
                target_x, target_y, target_yaw, target_idx, x_fine, y_fine = self.get_target_from_spline(tck, self.num_points)
            if self.check_point_behind_vehicle(x_fine[-1], y_fine[-1]) and (target_idx >= len(x_fine)-1):
                self.track_completed = True
                rospy.loginfo("Vehicle has reached the end.")
        elif tck is None:
            rospy.logwarn("No valid path or spline to follow.")
            return

        # Publish target pose
        self.publish_target_pose(target_x, target_y, target_yaw)

        # Publish target speed
        if not self.track_completed:
            u_fine = np.linspace(0, 1, self.num_points)
            curvature = self.compute_local_curvature(tck, x_fine, y_fine, u_fine, self.lookahead_distance)
            curv_target_speed = self.adjust_target_speed(curvature, self.max_target_speed, self.min_target_speed, self.max_curvature)
            acc_target_speed = self.acc(self.check_cars_on_trajectory(tck, 4.0))  # 3.0 is the car trajectory offset
            target_speed_val = min(curv_target_speed, acc_target_speed)
            #print(f"Target Speed: {target_speed_val:.2f} m/s, Curvature: {curvature:.3f}")
            self.publish_target_speed(target_speed_val)
        else:
            target_speed_val = 0.0
            curvature = 0.0
            self.publish_target_speed(target_speed_val)
            rospy.loginfo("Track completed, shutting down target pose node.")
            rospy.signal_shutdown("Track completed")
            return


        #rospy.loginfo_throttle(1.0, f"[TPN] Curvature: {curvature:.3f}, Target Speed: {target_speed_val:.2f}")
    
if __name__ == '__main__':
    try:
        target_pose_node_ = TargetPoseNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        rospy.loginfo("Target Pose Node terminated.")
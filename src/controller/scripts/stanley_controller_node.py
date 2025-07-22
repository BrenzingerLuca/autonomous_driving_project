#!/usr/bin/env python3

import rospy
import numpy as np
from geometry_msgs.msg import PoseStamped, TwistStamped, PointStamped
from nav_msgs.msg import Path
from simulation.msg import VehicleControl
from pathplanner.msg import FrenetTrajectory
from decisionmaker.srv import BrakeCmd

import math
from pprint import pprint
import tf.transformations

class StanleyControllerNode:
    def __init__(self):
        rospy.init_node('stanley_controller_node')

        # Stanley parameters
        self.k = rospy.get_param('~k', 1.4)
        self.Kp = rospy.get_param('~Kp', 0.8)
        self.L = rospy.get_param('~wheelbase', 1.28)
        self.max_steer = rospy.get_param('~max_steer_deg', 20.76) * np.pi / 180.0
        self.dt = rospy.get_param('~dt', 0.05)
        self.base_target_speed = 5.0  # Default target speed
        self.brake_cmd = False

        # State
        self.pose = None
        self.velocity = None
        self.trajectory = None
        self.last_target_idx = 0
        

        # ROS
        self.control_pub = rospy.Publisher('/car_command', VehicleControl, queue_size=1)
        rospy.Subscriber('/Unity_ROS_message_Rx/OurCar/CoM/pose', PoseStamped, self.pose_cb)
        rospy.Subscriber('/Unity_ROS_message_Rx/OurCar/CoM/twist', TwistStamped, self.velocity_cb)
        rospy.Subscriber('/local_planner/current_trajectory', Path, self.trajectory_cb)
        self.target_point_pub = rospy.Publisher('/stanley/target_point', PointStamped, queue_size=1)
        rospy.Service('/decisionmaker/brake_cmd', BrakeCmd, self.brake_cmd_cb)

        self.timer = rospy.Timer(rospy.Duration(self.dt), self.control_loop)
        rospy.loginfo("Stanley Controller Node initialized.")

    def brake_cmd_cb(self, request):
        try:
            self.brake_cmd = request.brake_cmd
            rospy.loginfo("Brake Command Processed")
            return True
        except Exception as e:
            rospy.logerr(f"Error processing brake command: {e}")
            return False

    def pose_cb(self, msg):
        self.pose = msg

    def velocity_cb(self, msg):
        self.velocity = msg

    def trajectory_cb(self, msg):
        
        if len(msg.poses) > 2:
            self.trajectory = msg
            # Convert trajectory points to numpy arrays for efficiency
            self.cx = np.array([p.pose.position.x for p in msg.poses])
            self.cy = np.array([p.pose.position.y for p in msg.poses])
            self.cyaw = np.array([self.quaternion_to_yaw(p.pose.orientation) for p in msg.poses])
        #else:
            #rospy.logwarn("Stanley: Received trajectory with less than 3 poses.")

    def compute_curvature(self, cx, cy, window=6):
        """
        Compute the maximum curvature over the next 'window' trajectory points.
        Returns the maximum curvature value.
        """
        max_curvature = 0.0
        for i in range(len(cx) - 2):
            point_distance = np.hypot(cx[i] - self.pose.pose.position.x, cy[i] - self.pose.pose.position.y)
            if point_distance > window:
                break  # Stop if we are beyond the window distance
            x1, y1 = cx[i], cy[i]
            x2, y2 = cx[i+1], cy[i+1]
            x3, y3 = cx[i+2], cy[i+2]
            # Calculate curvature using three consecutive points
            a = np.hypot(x2 - x1, y2 - y1)
            b = np.hypot(x3 - x2, y3 - y2)
            c = np.hypot(x3 - x1, y3 - y1)
            s = (a + b + c) / 2
            area = max(s * (s - a) * (s - b) * (s - c), 0)
            if area == 0:
                curvature = 0
            else:
                area = np.sqrt(area)
                curvature = 4 * area / (a * b * c)
            max_curvature = max(max_curvature, curvature)
            #print(f"Max Curvature between points {i}, {i+1}, {i+2}: {max_curvature:.4f}")
        return max_curvature

    def adjust_target_speed(self, base_speed, cx, cy, curvature_window=6, min_speed=1.0, max_curvature=0.07):
        """
        Reduce target speed if curvature is too high in the next curvature_window points.
        """
        curvature = self.compute_curvature(cx, cy, window=curvature_window)
        if curvature > max_curvature:
            # Reduce speed proportionally to curvature
            reduced_speed = max(min_speed, base_speed * (max_curvature / curvature))
            # rospy.loginfo(f"Curvature {curvature:.3f} > {max_curvature:.3f}, reducing speed to {reduced_speed:.2f}")
            return reduced_speed
        return base_speed

    def control_loop(self, event):
        # print(f'{self.pose is None}; {self.velocity is None}; {self.trajectory is None} \n')
        if self.pose is None or self.velocity is None or self.trajectory is None:
            return
        if len(self.trajectory.poses) < 2:
            rospy.logwarn_throttle(5.0, "Stanley: Trajectory not received or too short.")
            return

        cx = self.cx
        cy = self.cy
        cyaw = self.cyaw
        
        # Vehicle state
        x = self.pose.pose.position.x
        y = self.pose.pose.position.y
        q = self.pose.pose.orientation
        yaw = self.quaternion_to_yaw(q)
        v = np.hypot(self.velocity.twist.linear.x, self.velocity.twist.linear.y)

        # Stanley control
        state = {'x': x, 'y': y, 'yaw': yaw, 'v': v}
        delta, target_idx = self.stanley_control(state, cx, cy, cyaw, self.last_target_idx)

        # Publish the target point for visualization
        target_point_msg = PointStamped()
        target_point_msg.header.stamp = rospy.Time.now()
        target_point_msg.header.frame_id = "world"  # or your map frame
        target_point_msg.point.x = cx[target_idx]
        target_point_msg.point.y = cy[target_idx]
        target_point_msg.point.z = 0.0
        self.target_point_pub.publish(target_point_msg)
        
        # Adjust target speed based on curvature
        base_target_speed = self.base_target_speed
        target_speed = self.adjust_target_speed(base_target_speed, cx, cy, curvature_window=10, min_speed=2.0, max_curvature=0.05)

        # PID speed control
        throttle = self.Kp * (target_speed - v)
        throttle = np.clip(throttle, 0.0, 1.0)
        brake = 0.0
        if throttle < 0.01 and v > target_speed + 0.5:
            brake = 0.2  # simple brake logic

        if self.brake_cmd:
            throttle = 0.0
            brake = 1.0

        # Publish control
        ctrl = VehicleControl()
        ctrl.Throttle = throttle
        # Assume self.max_steer is your controller's max steering angle in radians
        # delta is the computed steering angle in radians
        normalized_steering = np.clip(delta / self.max_steer, -1.0, 1.0)
        ctrl.Steering = normalized_steering
        ctrl.Brake = brake
        ctrl.Reserved = 0.0
        self.control_pub.publish(ctrl)

    def stanley_control(self, state, cx, cy, cyaw, last_target_idx):
        # Find nearest point
        fx = state['x'] + self.L * np.cos(state['yaw']) #front axle x position
        fy = state['y'] + self.L * np.sin(state['yaw']) #front axle y position
        dx = cx - fx # Difference in x coordinates
        dy = cy - fy # Difference in y coordinates
        d = np.hypot(dx, dy) # Euclidean distance to all points
        target_idx = np.argmin(d) # Index of the closest point

        # Heading error
        theta_e = self.normalize_angle(state['yaw'] - cyaw[target_idx])
        # Cross track error
        front_axle_vec = [-np.cos(state['yaw'] + np.pi / 2), -np.sin(state['yaw'] + np.pi / 2)]
        error_front_axle = np.dot([dx[target_idx], dy[target_idx]], front_axle_vec)
        
        # print(np.rad2deg(state['yaw']) , np.rad2deg(cyaw[target_idx]), error_front_axle, target_idx)

        # make k velocity dependent
        #v = state['v'] + 1e-5  # Avoid division by zero
        #k = self.k / (v * 0.5)  # Adjust k based on velocity
        #k = np.clip(k, 0.4, 2)  # Limit k to a reasonable range
        # Stanley control law
        theta_d = np.arctan2(self.k * error_front_axle, state['v'] + 1e-5) #theta_d is the desired heading angle
        delta = theta_d  + theta_e 
        delta = np.clip(delta, -self.max_steer, self.max_steer)

        # Update last target index
        if target_idx > last_target_idx:
            self.last_target_idx = target_idx
        else:
            self.last_target_idx = min(target_idx + 1, len(cx) - 1)     

        # print(f"error front axle: {error_front_axle:.4f}\tv: {state['v']:.4f}\ttheta_d: {np.rad2deg(theta_d):.4f}\tyaw: {np.rad2deg(state['yaw']):.4f}\ttarget yaw: {np.rad2deg(cyaw[target_idx]):.4f}\ttheta_e: {np.rad2deg(theta_e):.4f}\tdelta: {np.rad2deg(delta):.4f}")        
        
        return delta, target_idx

    def normalize_angle(self, angle):
        return math.atan2(math.sin(angle), math.cos(angle)) # Normalize angle to [-pi, pi]

    def quaternion_to_yaw(self, q):
        # geometry_msgs/Quaternion to yaw
        #siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        #cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        quat = [q.x, q.y, q.z, q.w]
        _, _, yaw = tf.transformations.euler_from_quaternion(quat)
        return yaw

if __name__ == '__main__':
    try:
        StanleyControllerNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
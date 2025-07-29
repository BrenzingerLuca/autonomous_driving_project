#!/usr/bin/env python3

import rospy
import numpy as np
from geometry_msgs.msg import PoseStamped, TwistStamped, PointStamped
from nav_msgs.msg import Path
from simulation.msg import VehicleControl
from pathplanner.msg import FrenetTrajectory
from decisionmaker.srv import BrakeCmd
from controller.msg import TargetSpeed

import math
from pprint import pprint
import tf.transformations


class PIDController:
    def __init__(self, Kp, Ki, Kd, dt, output_limits=(None, None)):
        self.Kp = Kp
        self.Ki = Ki
        self.Kd = Kd
        self.dt = dt
        self.integral = 0.0
        self.prev_error = 0.0
        self.min_output, self.max_output = output_limits

    def reset(self):
        self.integral = 0.0
        self.prev_error = 0.0

    def compute(self, error):
        derivative = (error - self.prev_error) / self.dt
        output = self.Kp * error + self.Ki * self.integral + self.Kd * derivative

        # Pre-saturation output
        pre_sat_output = output

        # Apply output limits
        if self.max_output is not None:
            output = min(output, self.max_output)
        if self.min_output is not None:
            output = max(output, self.min_output)

        # Anti-windup: only integrate if not saturated or if error would help
        if output == pre_sat_output or (output == self.max_output and error < 0) or (output == self.min_output and error > 0):
            self.integral += error * self.dt

        self.prev_error = error
        return output


class StanleyControllerNode:
    def __init__(self):
        rospy.init_node('stanley_controller_node')

        # Parameters
        self.k = rospy.get_param('~k', 1.4)  # Stanley gain
        self.L = rospy.get_param('~wheelbase', 1.28)
        self.max_steer = rospy.get_param('~max_steer_deg', 20.76) * np.pi / 180.0
        self.dt = rospy.get_param('~dt', 0.05)
        self.target_speed = 0.0  # Default target speed
        self.brake_cmd = False

        Kp_speed = rospy.get_param('~Kp_speed', 0.2)
        Ki_speed = rospy.get_param('~Ki_speed', 0.1)
        Kd_speed = rospy.get_param('~Kd_speed', 0.05)

        Kp_steer = rospy.get_param('~Kp_steer', 1)
        Ki_steer = rospy.get_param('~Ki_steer', 0.1)
        Kd_steer = rospy.get_param('~Kd_steer', 0.1)

        # State
        self.pose = None
        self.velocity = None
        self.target_pose = None
        self.throttle = 0.0
        self.trajectory = None
        

        # ROS
        self.control_pub = rospy.Publisher('/car_command', VehicleControl, queue_size=1)
        rospy.Subscriber('/Unity_ROS_message_Rx/OurCar/CoM/pose', PoseStamped, self.pose_cb)
        rospy.Subscriber('/Unity_ROS_message_Rx/OurCar/CoM/twist', TwistStamped, self.velocity_cb)
        rospy.Subscriber('/controller/target_pose', PoseStamped, self.target_pose_cb)
        rospy.Subscriber('/controller/target_speed', TargetSpeed, self.target_speed_cb)
        #self.target_point_pub = rospy.Publisher('/stanley/target_point', PointStamped, queue_size=1)
        rospy.Service('/decisionmaker/brake_cmd', BrakeCmd, self.brake_cmd_cb)
        rospy.Subscriber('/local_planner/current_trajectory', Path, self.current_trajectory_cb)
        self.timer = rospy.Timer(rospy.Duration(self.dt), self.control_loop)

        self.speed_pid = PIDController(Kp_speed, Ki_speed, Kd_speed, self.dt, output_limits=(-1.0, 1.0))
        self.steer_pid = PIDController(Kp_steer, Ki_steer, Kd_steer, self.dt, output_limits=(-self.max_steer, self.max_steer))

        rospy.loginfo(f"Stanley Controller Node initialized with stanley gains: {self.k}.")


    def current_trajectory_cb(self, msg):
        
        if len(msg.poses) > 2:
            self.trajectory = msg
            # Convert trajectory points to numpy arrays for efficiency
            self.cx = np.array([p.pose.position.x for p in msg.poses])
            self.cy = np.array([p.pose.position.y for p in msg.poses])
            self.cyaw = np.array([self.quaternion_to_yaw(p.pose.orientation) for p in msg.poses])
        #else:
            #rospy.logwarn("Stanley: Received trajectory with less than 3 poses.")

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

    def target_pose_cb(self, msg):
        self.target_pose = msg.pose

    def target_speed_cb(self, msg):
        self.target_speed = msg.speed

    def stanley_control(self, state):
        # Find nearest point
        fx = state['x'] + self.L * np.cos(state['yaw']) #front axle x position
        fy = state['y'] + self.L * np.sin(state['yaw']) #front axle y position
        dx = self.target_pose.position.x - fx # Difference in x coordinates
        dy = self.target_pose.position.y - fy # Difference in y coordinates
        d = np.hypot(dx, dy) # Euclidean distance to all points

        # Heading error
        theta_e = self.normalize_angle(state['yaw'] - self.quaternion_to_yaw(self.target_pose.orientation))
        # Cross track error
        front_axle_vec = [-np.cos(state['yaw'] + np.pi / 2), -np.sin(state['yaw'] + np.pi / 2)]
        error_front_axle = np.dot([dx, dy], front_axle_vec)

        # Stanley control law
        theta_d = np.arctan2(self.k * error_front_axle, state['v'] + 1e-5) #theta_d is the desired heading angle
        delta = theta_d  + theta_e 
        delta = np.clip(delta, -self.max_steer, self.max_steer) 
        # print(f"error front axle: {error_front_axle:.4f}\tv: {state['v']:.4f}\ttheta_d: {np.rad2deg(theta_d):.4f}\tyaw: {np.rad2deg(state['yaw']):.4f}\ttarget yaw: {np.rad2deg(cyaw[target_idx]):.4f}\ttheta_e: {np.rad2deg(theta_e):.4f}\tdelta: {np.rad2deg(delta):.4f}") 
        return delta

    def normalize_angle(self, angle):
        return math.atan2(math.sin(angle), math.cos(angle)) # Normalize angle to [-pi, pi]

    def quaternion_to_yaw(self, q):
        _, _, yaw = tf.transformations.euler_from_quaternion([q.x, q.y, q.z, q.w])
        return yaw
    
    def control_loop(self, event):
        #print(f'{self.pose is None}; {self.velocity is None}; {self.trajectory is None}; {self.target_pose is None} \n')
        if self.pose is None or self.velocity is None or self.target_pose is None:
            return
        
        # Vehicle state
        x = self.pose.pose.position.x
        y = self.pose.pose.position.y
        q = self.pose.pose.orientation
        yaw = self.quaternion_to_yaw(q)
        v = np.hypot(self.velocity.twist.linear.x, self.velocity.twist.linear.y)
        state = {'x': x, 'y': y, 'yaw': yaw, 'v': v}

        # Stanley control
        delta = self.stanley_control(state)
        # Adjust steering angle with PID controller (not necessary for basic Stanley control)
        # delta = self.steer_pid.compute(delta)

        # get target speed
        target_speed = self.target_speed

        # PID Speed control
        if not self.brake_cmd:
            speed_error = target_speed - v
            throttle = self.speed_pid.compute(speed_error)
            brake = 0.0
            if throttle < 0.01 and v > target_speed + 0.5:
                brake = 0.2
        else:
            throttle = -1.0
            brake = 1.0
            self.speed_pid.reset()

        # print(f"Throttle: {throttle:.2f}, Target Speed: {target_speed:.2f}, Current Speed: {v:.2f}, Delta: {np.rad2deg(delta):.2f}")

        # Publish control
        ctrl = VehicleControl()
        ctrl.Throttle = throttle
        normalized_steering = np.clip(delta / self.max_steer, -1.0, 1.0)
        ctrl.Steering = normalized_steering
        ctrl.Brake = brake
        ctrl.Reserved = 0.0
        self.control_pub.publish(ctrl)

if __name__ == '__main__':
    try:
        StanleyControllerNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
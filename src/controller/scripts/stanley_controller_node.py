#!/usr/bin/env python3

import rospy
import numpy as np
from geometry_msgs.msg import PoseStamped, TwistStamped
from simulation.msg import VehicleControl
from pathplanner.msg import FrenetTrajectory
import math
from pprint import pprint
import tf.transformations

class StanleyControllerNode:
    def __init__(self):
        rospy.init_node('stanley_controller_node')

        # Stanley parameters
        self.k = rospy.get_param('~k', 0.8)
        self.Kp = rospy.get_param('~Kp', 1.0)
        self.L = rospy.get_param('~wheelbase', 1.28)
        self.max_steer = rospy.get_param('~max_steer_deg', 30.0) * np.pi / 180.0
        self.dt = rospy.get_param('~dt', 0.05)

        # State
        self.pose = None
        self.velocity = None
        self.trajectory = None
        self.last_target_idx = 0

        # ROS
        self.control_pub = rospy.Publisher('/car_command', VehicleControl, queue_size=1)
        rospy.Subscriber('/Unity_ROS_message_Rx/OurCar/CoM/pose', PoseStamped, self.pose_cb)
        rospy.Subscriber('/Unity_ROS_message_Rx/OurCar/CoM/twist', TwistStamped, self.velocity_cb)
        rospy.Subscriber('/trajectory', FrenetTrajectory, self.trajectory_cb)

        self.timer = rospy.Timer(rospy.Duration(self.dt), self.control_loop)
        rospy.loginfo("Stanley Controller Node initialized.")

    def pose_cb(self, msg):
        self.pose = msg

    def velocity_cb(self, msg):
        self.velocity = msg

    def trajectory_cb(self, msg):
        self.trajectory = msg
        # Convert trajectory points to numpy arrays for efficiency
        self.cx = np.array([p.x for p in msg.points])
        self.cy = np.array([p.y for p in msg.points])
        self.cyaw = np.array([p.theta for p in msg.points])

    def control_loop(self, event):
        print(f'{self.pose is None}; {self.velocity is None}; {self.trajectory is None} \n')
        if self.pose is None or self.velocity is None or self.trajectory is None:
            return
        if len(self.trajectory.points) < 2:
            rospy.logwarn_throttle(5.0, "Stanley: Trajectory not received or too short.")
            return

        #pprint(vars(event))

        # Extract trajectory arrays
        cx = getattr(self, 'cx', np.array([p.x for p in self.trajectory.points]))
        cy = getattr(self, 'cy', np.array([p.y for p in self.trajectory.points]))
        cyaw = getattr(self, 'cyaw', np.array([p.theta for p in self.trajectory.points]))
        target_speed = self.trajectory.points[0].v if hasattr(self.trajectory.points[0], 'v') else 5.0

        # Vehicle state
        x = self.pose.pose.position.x
        y = self.pose.pose.position.y
        q = self.pose.pose.orientation
        yaw = self.quaternion_to_yaw(q)
        v = self.velocity.twist.linear.x

        # Stanley control
        state = {'x': x, 'y': y, 'yaw': yaw, 'v': v}
        delta, self.last_target_idx = self.stanley_control(state, cx, cy, cyaw, self.last_target_idx)

        # PID speed control
        throttle = self.Kp * (target_speed - v)
        throttle = np.clip(throttle, 0.0, 1.0)
        brake = 0.0
        if throttle < 0.01 and v > target_speed + 0.5:
            brake = 0.2  # simple brake logic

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
        fx = state['x'] + self.L * np.cos(state['yaw'])
        fy = state['y'] + self.L * np.sin(state['yaw'])
        dx = cx - fx
        dy = cy - fy
        d = np.hypot(dx, dy)
        target_idx = np.argmin(d)

        # Heading error
        theta_e = self.normalize_angle(cyaw[target_idx] - state['yaw'])
        # Cross track error
        front_axle_vec = [-np.cos(state['yaw'] + np.pi / 2), -np.sin(state['yaw'] + np.pi / 2)]
        error_front_axle = np.dot([dx[target_idx], dy[target_idx]], front_axle_vec)
        # Stanley control law
        theta_d = np.arctan2(self.k * error_front_axle, state['v'] + 1e-5)
        delta = theta_e + theta_d
        delta = np.clip(delta, -self.max_steer, self.max_steer)
        return delta, target_idx

    def normalize_angle(self, angle):
        return math.atan2(math.sin(angle), math.cos(angle))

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
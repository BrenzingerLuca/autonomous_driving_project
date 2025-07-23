import rospy
import numpy as np
from geometry_msgs.msg import PoseStamped, TwistStamped, PointStamped
from nav_msgs.msg import Path
from pathplanner.msg import FrenetTrajectory
import math
from pprint import pprint
import tf.transformations

class TargetPoseNode:
    def __init__(self):
        rospy.init_node('target_point_node')

        # Parameters
        self.dt = rospy.get_param('~dt', 0.025)
        self.L = rospy.get_param('~wheelbase', 1.28)

        #State
        self.pose = None
        self.velocity = None
        self.trajectory = None
        self.global_segment_path = None
        self.last_target_idx = 0
        self.target_point = None

        # ROS initialization
        self.target_point_pub = rospy.Publisher('/controller/target_point', PointStamped, queue_size=1)
        rospy.Subscriber('/Unity_ROS_message_Rx/OurCar/CoM/pose', PoseStamped, self.pose_cb)
        # rospy.Subscriber('/Unity_ROS_message_Rx/OurCar/CoM/twist', TwistStamped, self.velocity_cb)
        rospy.Subscriber('/local_planner/current_trajectory', Path, self.current_trajectory_cb)
        rospy.Subscriber('/planner_adapter/path/global_segment_path', Path, self.global_segment_path_cb)
        self.timer = rospy.Timer(rospy.Duration(self.dt), self.publish_target_point)
        rospy.loginfo("Target Point Node initialized.")

    def pose_cb(self, msg):
        self.pose = msg

    def current_trajectory_cb(self, msg):
        self.trajectory = msg

    def global_segment_path_cb(self, msg):
        self.global_segment_path = msg

    def current_trajectory_cb(self, msg):
        
        if len(msg.poses) > 2:
            self.trajectory = msg
            # Convert trajectory points to numpy arrays for efficiency
            self.cx = np.array([p.pose.position.x for p in msg.poses])
            self.cy = np.array([p.pose.position.y for p in msg.poses])
            self.cyaw = np.array([self.quaternion_to_yaw(p.pose.orientation) for p in msg.poses])
        #else:
            #rospy.logwarn("Stanley: Received trajectory with less than 3 poses.")

    def global_segment_path_cb(self, msg):
        if len(msg.poses) > 2:
            self.global_segment_path = msg
            # Convert path points to numpy arrays for efficiency
            self.gx = np.array([p.pose.position.x for p in msg.poses])
            self.gy = np.array([p.pose.position.y for p in msg.poses])
        #else:
            #rospy.logwarn("Target Point: Received global segment path with less than 3 poses.")

    def quaternion_to_yaw(self, quaternion):
        euler = tf.transformations.euler_from_quaternion(
            [quaternion.x, quaternion.y, quaternion.z, quaternion.w])
        return euler[2]
    
    def calc_target_pose_from_trajectory(self, state, trajectory, trajectory_x, trajectory_y):
        # Find the closest point on the trajectory
        closest_idx = self.find_closest_point_idx(state, trajectory_x, trajectory_y)
        # Calculate target pose based on the closest point
        target_pose = self.pose_from_path(trajectory, closest_idx)
        return target_pose, closest_idx
    
    def find_closest_point_idx(self, state, trajectory_x, trajectory_y):
        fx = state['x'] + self.L * np.cos(state['yaw']) #front axle x position
        fy = state['y'] + self.L * np.sin(state['yaw']) #front axle y position
        dx = trajectory_x - fx # Difference in x coordinates
        dy = trajectory_y - fy # Difference in y coordinates
        d = np.hypot(dx, dy) # Euclidean distance to all points
        return np.argmin(d) # Index of the closest point
    
    def pose_from_path(path, idx):
        if idx < 0 or idx >= len(path.poses):
            rospy.logwarn("Index out of bounds for path poses.")
            return None
        return path.poses[idx].pose

    def find_target_pose(self):

        x = self.pose.pose.position.x
        y = self.pose.pose.position.y
        q = self.pose.pose.orientation
        yaw = self.quaternion_to_yaw(q)
        state = {'x': x, 'y': y, 'yaw': yaw, 'v': v}

        # Calculate target pose from current trajectory
        if self.trajectory is not None and len(self.trajectory.poses) > 2:
            target_pose, target_idx = self.calc_target_pose_from_trajectory(self, state, self.trajectory, self.cx, self.cy)

        #

        # If no target pose is found, use the global segment path as a fallback
        if target_pose is None:
            rospy.logwarn("No current trajectory available. Switching to global path segment.")
            if self.global_segment_path is not None and len(self.global_segment_path.poses) > 2:
                target_pose = self.calc_target_pose_from_trajectory(self, state, self.global_segment_path, self.gx, self.gy)
            else:
                rospy.logwarn("No global segment path available.")
            return None

        return target_pose
        
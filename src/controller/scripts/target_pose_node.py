import rospy
import numpy as np
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from controller.msg import TargetSpeed
import math
import tf.transformations
from scipy import interpolate

class TargetPoseNode:
    def __init__(self):
        rospy.init_node('target_pose_node')

        # Parameters
        self.dt = rospy.get_param('~dt', 0.05)
        self.L = rospy.get_param('~wheelbase', 1.28)
        self.target_distance_threshold = rospy.get_param('~target_distance_threshold', 0.5)
        self.max_target_speed = rospy.get_param('~max_target_speed', 5.0)
        if not rospy.has_param('~max_target_speed'):
            rospy.set_param('~max_target_speed', self.max_target_speed)
        self.min_target_speed = rospy.get_param('~min_target_speed', 1.7)
        if not rospy.has_param('~min_target_speed'):
            rospy.set_param('~min_target_speed', self.min_target_speed)
        self.max_curvature = rospy.get_param('~max_curvature', 0.07)
        self.lookahead_distance = rospy.get_param('~lookahead_distance', 6.0)
        self.num_points = rospy.get_param('~num_points', 200)
        self.global_tck = None

        # State
        self.pose = None
        self.trajectory = None
        self.global_segment_path = None
        self.cx, self.cy = [], []
        self.gx, self.gy = [], []
        self.track_completed = False

        # ROS initialization
        self.target_pose_pub = rospy.Publisher('/controller/target_pose', PoseStamped, queue_size=1)
        self.target_speed_pub = rospy.Publisher('/controller/target_speed', TargetSpeed, queue_size=1)
        rospy.Subscriber('/Unity_ROS_message_Rx/OurCar/CoM/pose', PoseStamped, self.pose_cb)
        rospy.Subscriber('/local_planner/current_trajectory', Path, self.trajectory_cb)
        rospy.Subscriber('/planner_adapter/path/global_segment_path', Path, self.global_segment_path_cb)
        self.timer = rospy.Timer(rospy.Duration(self.dt), self.update)

        rospy.loginfo("Target Pose Node with spline fitting and global path fallback initialized.")

    def pose_cb(self, msg):
        self.pose = msg

    def trajectory_cb(self, msg):
        if len(msg.poses) > 2:
            self.trajectory = msg
            self.cx = np.array([p.pose.position.x for p in msg.poses])
            self.cy = np.array([p.pose.position.y for p in msg.poses])

    def global_segment_path_cb(self, msg):
        if len(msg.poses) > 2:
            self.global_segment_path = msg
            self.gx = np.array([p.pose.position.x for p in msg.poses])
            self.gy = np.array([p.pose.position.y for p in msg.poses])

    def get_state(self):
        x = self.pose.pose.position.x
        y = self.pose.pose.position.y
        q = self.pose.pose.orientation
        yaw = self.quaternion_to_yaw(q)
        return {'x': x, 'y': y, 'yaw': yaw}
    
    def get_front_axle_xy(self):
        state = self.get_state()
        fx = state['x'] + self.L * np.cos(state['yaw'])
        fy = state['y'] + self.L * np.sin(state['yaw'])
        return fx, fy

    def quaternion_to_yaw(self, q):
        _, _, yaw = tf.transformations.euler_from_quaternion([q.x, q.y, q.z, q.w])
        return yaw

    def fit_spline(self, cx, cy):
        if len(cx) < 4:
            return None
        try:
            tck, u = interpolate.splprep([cx, cy], s=0)
            return tck
        except:
            rospy.logwarn("Failed to fit spline.")
            return None

    def get_target_from_spline(self, state, tck, num_points):
        u_fine = np.linspace(0, 1, num_points)
        x_fine, y_fine = interpolate.splev(u_fine, tck)
        fx, fy = self.get_front_axle_xy()
        dists = np.hypot(np.array(x_fine) - fx, np.array(y_fine) - fy)
        idx = np.argmin(dists)
        dx, dy = interpolate.splev(u_fine, tck, der=1)
        target_yaw = math.atan2(dy[idx], dx[idx])

        return x_fine[idx], y_fine[idx], target_yaw, idx, x_fine, y_fine
    
    def compute_local_curvature(self, tck, x_fine, y_fine, u_fine, lookahead_distance):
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
        """Smoother speed adjustment based on curvature"""
        if curvature <= max_curvature:
            return max_speed
        
        # Exponential decay for smoother speed reduction
        decay_factor = np.exp(-2.0 * (curvature - max_curvature))
        speed = max_speed * decay_factor
        return np.clip(speed, min_speed, max_speed)
    
    def check_point_behind_vehicle(self, target_x, target_y):
        state = self.get_state()
        fx = state['x'] + self.L * np.cos(state['yaw'])
        fy = state['y'] + self.L * np.sin(state['yaw'])
        dx = target_x - fx
        dy = target_y - fy
        front_axle_forward_vec = [np.cos(state['yaw']), np.sin(state['yaw'])]
        dist_long_front_axle = np.dot([dx, dy], front_axle_forward_vec)
        return dist_long_front_axle < self.target_distance_threshold

    def update(self, event):
        if self.pose is None:
            return

        state = self.get_state()
        tck = None
        target_x, target_y = None, None

        if self.trajectory is not None and len(self.cx) > 3:
            tck = self.fit_spline(self.cx, self.cy)
            if tck:
                target_x, target_y, target_yaw, target_idx, x_fine, y_fine = self.get_target_from_spline(state, tck, self.num_points)
                # Check if target is behind the vehicle
                if self.check_point_behind_vehicle(x_fine[-1], y_fine[-1]):
                    # rospy.loginfo("Switching to global segment path due to forward progress.")
                    tck = None  # force fallback to global path

        if tck is None and self.global_segment_path is not None and len(self.gx) > 3:
            #print(len(self.gx), len(self.gy))
            tck = self.fit_spline(self.gx[::20], self.gy[::20]) # downsample for spline fitting
            if tck:
                target_x, target_y, target_yaw, target_idx, x_fine, y_fine = self.get_target_from_spline(state, tck, self.num_points)
                # print(f"Point behind vehicle: {self.check_point_behind_vehicle(x_fine[-1], y_fine[-1])}, Target index: {target_idx}, Total points: {len(x_fine)}")
                self.global_tck = tck
            else:
                # rospy.logwarn("Global path spline fitting failed.")
                tck = self.global_tck  # Use previous global path if available
            if self.check_point_behind_vehicle(x_fine[-1], y_fine[-1]) and (target_idx >= len(x_fine)-1):
                self.track_completed = True
                rospy.loginfo("Vehicle has reached the end.")
        elif tck is None:
            rospy.logwarn("No valid path or spline to follow.")
            return

        # Publish target pose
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

        # Publish target speed
        if not self.track_completed:
            u_fine = np.linspace(0, 1, self.num_points)
            curvature = self.compute_local_curvature(tck, x_fine, y_fine, u_fine, self.lookahead_distance)
            target_speed_val = self.adjust_target_speed(curvature, self.max_target_speed, self.min_target_speed, self.max_curvature)
        else:
            target_speed_val = 0.0
            curvature = 0.0

        speed_msg = TargetSpeed()
        speed_msg.speed = target_speed_val
        self.target_speed_pub.publish(speed_msg)

        #rospy.loginfo_throttle(1.0, f"[TPN] Curvature: {curvature:.3f}, Target Speed: {target_speed_val:.2f}")

        if self.track_completed:
            rospy.loginfo("Track completed, shutting down target pose node.")
            rospy.signal_shutdown("Track completed")
            return
    
if __name__ == '__main__':
    try:
        target_pose_node_ = TargetPoseNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        rospy.loginfo("Target Pose Node terminated.")
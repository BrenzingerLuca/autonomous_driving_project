#!/usr/bin/env python3
# =============================================================================
# Car Position Estimator Node
#
# Subscribes to object detector results and depth image, estimates 3D positions,
# and publishes car positions and RViz markers.
#
# Author: Team23
# Date: 2025-07-10
# =============================================================================

import rospy
from perception.msg import BoundingBoxes, Car, CarArray
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray, ColorRGBA, String
from sensor_msgs.msg import CameraInfo
from cv_bridge import CvBridge
import numpy as np
import math
import message_filters
from geometry_msgs.msg import TransformStamped, PointStamped
from visualization_msgs.msg import Marker
import tf2_ros
import tf2_geometry_msgs
import time
from geometry_msgs.msg import Point

class CarPositionEstimatorNode:
    def __init__(self):
        """Initializes node, publishers, subscribers, TF tools and parameters."""
        rospy.loginfo("Initializing Car Position Estimator Node...")

        # Initialize camera intrinsics variables
        self.cam_info_received = False
        self.fx = self.fy = self.cx = self.cy = None
        self.depth_width = self.depth_height = None
        self.fov = None
        self.bridge = CvBridge()

        # Subscribe to camera info to get intrinsics
        rospy.Subscriber("/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraRight/camera_info", 
                         CameraInfo, self.camera_info_callback)

        # TF2 tools
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        # Publishers
        self.marker_pub = rospy.Publisher(
            '/perception/car_position_detector/car_markers', Marker, queue_size=10)
        self.pub_car_positions = rospy.Publisher(
            '/perception/car_position_detector/car_positions', 
            CarArray, queue_size=10)

        # Subscribe to detection and depth topics with synchronization
        det_sub = message_filters.Subscriber(
            '/perception/object_detector/detections', BoundingBoxes)
        depth_sub = message_filters.Subscriber(
            '/perception/depth_image_float', Image)
        ts = message_filters.ApproximateTimeSynchronizer([det_sub, depth_sub], 
                                                         queue_size=10, slop=0.1)
        ts.registerCallback(self.synced_callback)

        # Car tracking parameters
        self.tracked_cars = {}
        self.min_speed_threshold = rospy.get_param("~min_speed_threshold", 1)
        self.max_track_distance = rospy.get_param("~max_track_distance", 2)

    def camera_info_callback(self, msg):
        """Callback to set camera intrinsic parameters from CameraInfo message."""
        if self.cam_info_received:
            return

        self.fx = msg.K[0]
        self.fy = msg.K[4]
        self.cx = msg.K[2]
        self.cy = msg.K[5]
        self.depth_width = msg.width
        self.depth_height = msg.height

        self.fov = 2 * math.atan2(self.depth_width, 2 * self.fx)
        self.cam_info_received = True

        rospy.loginfo(f"Camera parameters updated from CameraInfo:")
        rospy.loginfo(f"  Resolution: {self.depth_width}x{self.depth_height}")
        rospy.loginfo(f"  fx={self.fx:.2f}, fy={self.fy:.2f}, cx={self.cx:.2f}, cy={self.cy:.2f}")
        rospy.loginfo(f"  Estimated HFOV: {math.degrees(self.fov):.2f} degrees")

    def synced_callback(self, det_msg, depth_msg):
        """Processes synchronized detection and depth messages to estimate 3D positions."""
        if not self.cam_info_received:
            rospy.logwarn_throttle(5.0, "Waiting for CameraInfo to initialize camera intrinsics...")
            return

        try:
            cv_depth = self.bridge.imgmsg_to_cv2(depth_msg, '32FC1')
        except Exception as e:
            rospy.logerr(f"cv_bridge error: {e}")
            return

        car_data = []
        dets = det_msg.data
        for i in range(0, len(dets), 6):
            x1, y1, x2, y2, cls, conf = dets[i:i+6]
            if cls != 2:
                continue

            width = x2 - x1
            height = y2 - y1
            u_start = int(x1 + 0.1 * width)
            u_end = int(x2 - 0.1 * width)
            v_start = int(y1 + 0.5 * height)
            v_end = y2

            points_3d = []
            for v in range(v_start, v_end, 2):
                for u in range(u_start, u_end, 2):
                    z = float(cv_depth[v, u])
                    if np.isnan(z) or z <= 0.1:
                        continue
                    x = (u - self.cx) * z / self.fx
                    y = (v - self.cy) * z / self.fy
                    points_3d.append((x, y, z))

            if len(points_3d) < 10:
                rospy.logwarn("Insufficient valid depth points for 3D estimation.")
                continue

            X, Y, Z = np.median(points_3d, axis=0)
            self.process_car(i // 6, X, Y, Z, conf / 1000.0, car_data)

        # Publish car data as CarArray message
        car_array_msg = CarArray()
        car_array_msg.header.stamp = rospy.Time.now()
        car_array_msg.header.frame_id = "world"
        car_array_msg.cars = car_data
        self.pub_car_positions.publish(car_array_msg)

    def process_car(self, idx, X, Y, Z, conf, car_data):
        """Transforms and tracks car position, publishes markers and car data."""
        cam_point = PointStamped()
        cam_point.header.frame_id = "OurCar/Sensors/RGBCameraRight"
        cam_point.header.stamp = rospy.Time(0)
        cam_point.point.x, cam_point.point.y, cam_point.point.z = X, Y, Z

        try:
            world_point = self.tf_buffer.transform(cam_point, "world", rospy.Duration(0.1))
        except Exception as e:
            rospy.logwarn(f"TF transform failed: {e}")
            return

        wx, wy, wz = world_point.point.x, world_point.point.y, world_point.point.z
        now = time.time()
        position = (wx, wy, wz)
        car_id = self.match_or_create_track_id(wx, wy, wz)

        if car_id not in self.tracked_cars:
            from collections import deque
            self.tracked_cars[car_id] = deque(maxlen=10)
        self.tracked_cars[car_id].append((now, wx, wy, wz))

        N = min(5, len(self.tracked_cars[car_id]))
        pos_array = np.array([[x, y, z] for (_, x, y, z) in list(self.tracked_cars[car_id])[-N:]])
        med_x, med_y, med_z = np.median(pos_array, axis=0)

        speed, direction = self.compute_direction_and_speed(car_id)
        distance_from_origin = np.linalg.norm([med_x, med_y, med_z])
        distance_from_ego_car = Z
        lateral_offset = X
        
        # Create structured car data dictionary (using world coordinates)
        car_info = Car()
        car_info.id = car_id
        car_info.confidence = float(conf)
        car_info.distance_from_ego_car = float(distance_from_ego_car)
        car_info.lateral_offset_from_ego_car = float(lateral_offset)
        car_info.x_global = float(med_x)
        car_info.y_global = float(med_y)
        car_info.speed = float(speed)
        car_info.direction_x = float(direction[0])
        car_info.direction_y = float(direction[1])
        car_info.direction_z = float(direction[2])
        car_data.append(car_info)

        self.publish_marker("yolo_car_" + str(car_id), med_x, med_y, 0.5, 3.0, 3.0, 3.0,
                            self.get_color_by_id(car_id), Marker.CUBE)

        arrow_length = min(speed * 1.5, 10.0)
        arrow_start = Point(x=med_x, y=med_y, z=med_z + 1.0)
        arrow_end = Point(
            x=med_x + direction[0] * arrow_length,
            y=med_y + direction[1] * arrow_length,
            z=med_z + direction[2] * arrow_length + 1.0
        )
        self.publish_arrow_marker(car_id, arrow_start, arrow_end,
                                  self.get_color_by_id(car_id))

    def publish_marker(self, namespace, x, y, z, sx, sy, sz, color, marker_type):
        """Publishes a visualization marker at a 3D position."""
        marker = Marker()
        marker.header.frame_id = "world"
        marker.header.stamp = rospy.Time.now()
        marker.ns = namespace
        marker.id = 0
        marker.type = marker_type
        marker.action = Marker.ADD
        marker.pose.position.x = x
        marker.pose.position.y = y
        marker.pose.position.z = z
        marker.pose.orientation.w = 1.0
        marker.scale.x = sx
        marker.scale.y = sy
        marker.scale.z = sz
        marker.color = color
        marker.lifetime = rospy.Duration(1)
        self.marker_pub.publish(marker)

    def publish_arrow_marker(self, car_id, start_point, end_point, color):
        """Publishes an arrow marker showing car movement direction."""
        marker = Marker()
        marker.header.frame_id = "world"
        marker.header.stamp = rospy.Time.now()
        marker.ns = "car_arrows"
        marker.id = car_id
        marker.type = Marker.ARROW
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.3
        marker.scale.y = 0.5
        marker.scale.z = 0.5
        marker.color = color
        marker.lifetime = rospy.Duration(1.0)
        marker.points = [start_point, end_point]
        self.marker_pub.publish(marker)

    def match_or_create_track_id(self, x, y, z, max_distance=1.5):
        """Finds a matching track ID or assigns a new one based on proximity."""
        for track_id, positions in self.tracked_cars.items():
            _, tx, ty, tz = positions[-1]
            dist = math.sqrt((x - tx)**2 + (y - ty)**2 + (z - tz)**2)
            if dist < max_distance:
                return track_id

        new_id = max(self.tracked_cars.keys(), default=-1) + 1
        from collections import deque
        self.tracked_cars[new_id] = deque(maxlen=10)
        return new_id

    def get_color_by_id(self, idx):
        """Returns a unique color from a palette based on the car ID."""
        palette = [
            (0.0, 0.0, 1.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0),
            (1.0, 1.0, 0.0), (1.0, 0.0, 1.0), (0.0, 1.0, 1.0),
            (1.0, 0.5, 0.0), (0.5, 0.0, 1.0)
        ]
        r, g, b = palette[idx % len(palette)]
        return ColorRGBA(r, g, b, 0.8)

    def compute_direction_and_speed(self, car_id):
        """Computes speed and movement direction from tracked positions."""
        data = self.tracked_cars.get(car_id, [])
        if len(data) < 2:
            return 0.0, (0.0, 0.0, 0.0)

        (t0, x0, y0, z0), (t1, x1, y1, z1) = data[0], data[-1]
        dt = t1 - t0
        if dt <= 0.01:
            return 0.0, (0.0, 0.0, 0.0)

        dx, dy, dz = x1 - x0, y1 - y0, z1 - z0
        distance = math.sqrt(dx ** 2 + dy ** 2 + dz ** 2)
        speed = distance / dt
        norm = math.sqrt(dx ** 2 + dy ** 2 + dz ** 2)
        if norm == 0:
            return speed, (0.0, 0.0, 0.0)

        direction = (dx / norm, dy / norm, dz / norm)
        return speed, direction


if __name__ == '__main__':
    rospy.init_node('car_position_estimator_node')
    CarPositionEstimatorNode()
    rospy.spin()

#!/usr/bin/env python3
# =============================================================================
# Traffic Light Estimator Node
#
# Subscribes to object detector results and depth image, estimates 3D positions
# and color for detected traffic lights, and publishes status and RViz markers.
#
# Author: Team23
# Date: 2025-07-10
# =============================================================================

import rospy
from sensor_msgs.msg import Image
from perception.msg import BoundingBoxes, TrafficLight, TrafficLightArray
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
import cv2

class TrafficLightEstimatorNode:
    def __init__(self):
        """
        Initializes subscribers, publishers, TF buffer/listener, and synchronizer
        for detection, depth, and RGB image topics.
        """
        rospy.loginfo("Initializing Traffic Light Estimator Node...")

        self.cam_info_received = False
        self.fx = self.fy = self.cx = self.cy = None
        self.depth_width = self.depth_height = None
        self.fov = None

        rospy.Subscriber(
            "/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraRight/camera_info",
            CameraInfo, self.camera_info_callback)

        self.bridge = CvBridge()

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        self.marker_pub = rospy.Publisher(
            '/perception/traffic_light_estimator/traffic_light_markers',
            Marker, queue_size=10)

        self.pub_traffic_light_status = rospy.Publisher(
            '/perception/traffic_light_estimator/traffic_light_status',
            TrafficLightArray, queue_size=10)

        det_sub = message_filters.Subscriber(
            '/perception/object_detector/detections', BoundingBoxes)
        depth_sub = message_filters.Subscriber(
            '/perception/depth_image_aligned', Image)
        rgb_sub = message_filters.Subscriber(
            '/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraRight/image_raw',
            Image)

        ts = message_filters.ApproximateTimeSynchronizer(
            [det_sub, depth_sub, rgb_sub], queue_size=10, slop=15)
        ts.registerCallback(self.synced_callback)

    def camera_info_callback(self, msg):
        """
        Callback to extract and store camera intrinsics from CameraInfo message.
        """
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

        rospy.loginfo("Camera parameters updated from CameraInfo:")
        rospy.loginfo(f"  Resolution: {self.depth_width}x{self.depth_height}")
        rospy.loginfo(f"  fx={self.fx:.2f}, fy={self.fy:.2f}, "
                      f"cx={self.cx:.2f}, cy={self.cy:.2f}")
        rospy.loginfo(f"  Estimated HFOV: {math.degrees(self.fov):.2f} deg")

    def synced_callback(self, det_msg, depth_msg, rgb_msg):
        """
        Processes synchronized detection, depth, and RGB image messages.
        Extracts 3D position and determines traffic light status.
        """
        try:
            cv_depth = self.bridge.imgmsg_to_cv2(depth_msg, '32FC1')
            cv_rgb = self.bridge.imgmsg_to_cv2(rgb_msg, 'bgr8')
        except Exception as e:
            rospy.logerr(f"cv_bridge error: {e}")
            return

        status_list = []
        dets = det_msg.data

        for i in range(0, len(dets), 6):
            x1, y1, x2, y2, cls, conf = dets[i:i+6]
            if cls != 9:
                continue

            width = x2 - x1
            height = y2 - y1
            u_start = int(x1 + 0.2 * width)
            u_end = int(x2 - 0.2 * width)
            v_start = int(y1 + 0.2 * height)
            v_end = int(y2 - 0.2 * height)

            points_3d = []
            for v in range(v_start, v_end, 2):
                for u in range(u_start, u_end, 2):
                    z = float(cv_depth[v, u])
                    if np.isnan(z) or z <= 0.1:
                        continue
                    x = (u - self.cx) * z / self.fx
                    y = (v - self.cy) * z / self.fy
                    points_3d.append((x, y, z))

            if len(points_3d) < 4:
                rospy.logwarn("Insufficient valid depth points.")
                continue

            X, Y, Z = np.median(points_3d, axis=0)
            self.process_traffic_light(
                i // 6, x1, y1, x2, y2, cv_rgb, X, Y, Z, status_list)

        self.publish_traffic_light_info(status_list)

    def process_traffic_light(self, idx, x1, y1, x2, y2, cv_rgb, X, Y, Z,
                               status_list):
        """
        Analyzes cropped RGB image of traffic light to detect red/green status,
        transforms 3D position to world frame, and adds marker/status info.
        """
        crop = cv_rgb[y1:y2, x1:x2]
        status = 1
        color = ColorRGBA(0.0, 1.0, 0.0, 0.9)
        red_pixels = green_pixels = 0

        if crop.size > 0:
            hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
            mask_red1 = cv2.inRange(hsv, np.array([0, 70, 50]),
                                    np.array([10, 255, 255]))
            mask_red2 = cv2.inRange(hsv, np.array([160, 70, 50]),
                                    np.array([180, 255, 255]))
            mask_red = mask_red1 | mask_red2
            mask_green = cv2.inRange(hsv, np.array([40, 70, 50]),
                                     np.array([90, 255, 255]))
            red_pixels = int(np.count_nonzero(mask_red))
            green_pixels = int(np.count_nonzero(mask_green))

            if red_pixels >= 5:
                status = 0
                color = ColorRGBA(1.0, 0.0, 0.0, 0.9)

        cam_point = PointStamped()
        cam_point.header.frame_id = "OurCar/Sensors/RGBCameraRight"
        cam_point.header.stamp = rospy.Time(0)
        cam_point.point.x = X
        cam_point.point.y = Y
        cam_point.point.z = Z

        try:
            world_point = self.tf_buffer.transform(
                cam_point, "world", rospy.Duration(0.1))
        except Exception as e:
            rospy.logwarn(f"TF transform failed: {e}")
            return

        rel_x_percent = ((x1 + x2) / 2 - self.cx) / self.cx * 100

        # Create structured traffic light data dictionary (using world coordinates)
        traffic_light_info = TrafficLight()
        traffic_light_info.id = int(idx)
        traffic_light_info.status = "red" if status == 0 else "green"
        traffic_light_info.status_numeric = int(status)
        traffic_light_info.confidence = float(red_pixels + green_pixels)
        traffic_light_info.lateral_offset_percent = float(rel_x_percent)
        traffic_light_info.red_pixels = int(red_pixels)
        traffic_light_info.green_pixels = int(green_pixels)
        traffic_light_info.x_global = float(world_point.point.x)
        traffic_light_info.y_global = float(world_point.point.y)
        traffic_light_info.z_global = float(world_point.point.z)
        traffic_light_info.distance_from_ego_car = float(Z)
        status_list.append(traffic_light_info)

        self.publish_marker(
            f"yolo_traffic_light_{idx}",
            world_point.point.x, world_point.point.y,
            world_point.point.z + 2.0,
            1.0, 1.0, 1.0, color, Marker.SPHERE)

    def publish_traffic_light_info(self, info_list):
        """
        Publishes traffic light detection results as TrafficLightArray message.
        """
        traffic_light_array_msg = TrafficLightArray()
        traffic_light_array_msg.header.stamp = rospy.Time.now()
        traffic_light_array_msg.header.frame_id = "world"
        traffic_light_array_msg.traffic_lights = info_list
        self.pub_traffic_light_status.publish(traffic_light_array_msg)

    def publish_marker(self, namespace, x, y, z, sx, sy, sz, color, marker_type):
        """
        Publishes RViz marker at given 3D position with specified color/scale.
        """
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

if __name__ == '__main__':
    rospy.init_node('traffic_light_estimator_node')
    TrafficLightEstimatorNode()
    rospy.spin()

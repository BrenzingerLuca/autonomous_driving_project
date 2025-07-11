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
from perception.msg import BoundingBoxes
from std_msgs.msg import Float32MultiArray
from std_msgs.msg import ColorRGBA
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
        rospy.loginfo("Initializing Traffic Light Estimator Node...")
        # Camera intrinsics (default, can be updated from CameraInfo if needed)
        self.cam_info_received = False
        rospy.Subscriber("/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraRight/camera_info", 
                         CameraInfo, self.camera_info_callback)
        
        # Placeholder values until CameraInfo is received
        self.fx = self.fy = self.cx = self.cy = None
        self.depth_width = self.depth_height = None
        self.fov = None
        self.cam_info_received = False
        rospy.Subscriber("/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraRight/camera_info", CameraInfo, self.camera_info_callback)
        self.bridge = CvBridge()

        # TF2 tools
        self.tf_broadcaster = tf2_ros.TransformBroadcaster()
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        # Publishers
        self.marker_pub = rospy.Publisher('/perception/traffic_light_estimator/traffic_light_markers', Marker, queue_size=10)
        self.pub_traffic_light_status = rospy.Publisher('/perception/traffic_light_estimator/traffic_light_status', Float32MultiArray, queue_size=10)
        # Subscribe to detection and depth topics, synchronize
        det_sub = message_filters.Subscriber('/perception/object_detector/detections', BoundingBoxes)
        depth_sub = message_filters.Subscriber('/perception/depth_image_aligned', Image)
        rgb_sub = message_filters.Subscriber('/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraRight/image_raw', Image)
        ts = message_filters.ApproximateTimeSynchronizer([det_sub, depth_sub, rgb_sub], queue_size=10, slop=15)
        ts.registerCallback(self.synced_callback)

    def camera_info_callback(self, msg):
        if self.cam_info_received:
            return  # Use only the first valid camera info

        self.fx = msg.K[0]
        self.fy = msg.K[4]
        self.cx = msg.K[2]
        self.cy = msg.K[5]
        self.depth_width = msg.width
        self.depth_height = msg.height

        # Estimate horizontal FOV from fx and image width
        self.fov = 2 * math.atan2(self.depth_width, 2 * self.fx)
        self.cam_info_received = True

        rospy.loginfo(f"Camera parameters updated from CameraInfo:")
        rospy.loginfo(f"  Resolution: {self.depth_width}x{self.depth_height}")
        rospy.loginfo(f"  fx={self.fx:.2f}, fy={self.fy:.2f}, cx={self.cx:.2f}, cy={self.cy:.2f}")
        rospy.loginfo(f"  Estimated HFOV: {math.degrees(self.fov):.2f} degrees")

    def synced_callback(self, det_msg, depth_msg, rgb_msg):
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
            # Only process traffic lights (class==9)
            if cls != 9:
                continue
            # Select region for depth extraction (inner 60% horizontally, crop 20% sides)
            width = x2 - x1
            height = y2 - y1
            u_start = int(x1 + 0.2 * width)
            u_end = int(x2 - 0.2 * width)
            v_start = int(y1 + 0.2 * height)
            v_end = int(y2 - 0.2 * height)
            # Collect valid 3D points from depth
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
                rospy.logwarn("Insufficient valid depth points for 3D estimation.")
                continue
            # Use median for robust 3D position
            X, Y, Z = np.median(points_3d, axis=0)
            self.process_traffic_light(i//6, x1, y1, x2, y2, cv_rgb, X, Y, Z, status_list)

        # Publish all traffic light info in one message
        self.publish_traffic_light_info(status_list)

    def process_traffic_light(self, idx, x1, y1, x2, y2, cv_rgb, X, Y, Z, status_list):
        crop = cv_rgb[y1:y2, x1:x2]
        status = 1  # Default: green light
        color = ColorRGBA(0.0, 1.0, 0.0, 0.9)
        red_pixels = green_pixels = 0
        if crop.size > 0:
            hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
            mask_red = cv2.inRange(hsv, np.array([0, 70, 50]), np.array([10, 255, 255])) | \
                       cv2.inRange(hsv, np.array([160, 70, 50]), np.array([180, 255, 255]))
            mask_green = cv2.inRange(hsv, np.array([40, 70, 50]), np.array([90, 255, 255]))
            red_pixels = int(np.count_nonzero(mask_red))
            green_pixels = int(np.count_nonzero(mask_green))
            if red_pixels >= 5:
                status = 0
                color = ColorRGBA(1.0, 0.0, 0.0, 0.9)

        # Erst PointStamped erzeugen und transformieren
        cam_point = PointStamped()
        cam_point.header.frame_id = "OurCar/Sensors/RGBCameraRight"
        cam_point.header.stamp = rospy.Time(0)
        cam_point.point.x, cam_point.point.y, cam_point.point.z = X, Y, Z

        try:
            world_point = self.tf_buffer.transform(cam_point, "world", rospy.Duration(0.1))
        except Exception as e:
            rospy.logwarn(f"TF transform failed (traffic light): {e}")
            return

        rel_x_percent = ((x1 + x2) / 2 - self.cx) / self.cx * 100

        status_list.append({
            'index': float(idx),
            'status': float(status),
            'rel_x_percent': float(rel_x_percent),
            'red_pixels': float(red_pixels),
            'green_pixels': float(green_pixels),
            'world_x': world_point.point.x,
            'world_y': world_point.point.y,
            'world_z': world_point.point.z
        })

        self.publish_marker(f"yolo_traffic_light_{idx}",
                            world_point.point.x, world_point.point.y, world_point.point.z + 2.0,
                            1.0, 1.0, 1.0, color, Marker.SPHERE)

    def publish_traffic_light_info(self, info_list):
        msg = Float32MultiArray()
        for entry in info_list:
            msg.data.extend([
                entry['index'],
                entry['status'],
                entry['rel_x_percent'],
                entry['red_pixels'],
                entry['green_pixels'],
                entry['world_x'],
                entry['world_y'],
                entry['world_z']
            ])
        self.pub_traffic_light_status.publish(msg)

    def publish_marker(self, namespace, x, y, z, sx, sy, sz, color, marker_type):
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

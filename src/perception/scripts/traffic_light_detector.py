#!/usr/bin/env python3
# =============================================================================
# YOLO Traffic Light and Car Detection Node
#
# This ROS node detects cars and traffic lights in RGB images using a YOLOv8 model,
# estimates their 3D positions using depth images, and publishes visualization
# markers and traffic light status (including color and pixel statistics).
#
# Author: Team23
# Date: 2025-07-10
# =============================================================================

import rospy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from ultralytics import YOLO
import cv2
import numpy as np
import math
import message_filters
import tf2_ros
from geometry_msgs.msg import TransformStamped, PointStamped
from visualization_msgs.msg import Marker
from std_msgs.msg import ColorRGBA, Float32MultiArray
import tf2_geometry_msgs
from collections import defaultdict, deque


class YoloTrafficAndCarNode:
    def __init__(self):
        """
        Initialize the YOLO Traffic Light & Car Detector node.
        Sets up model, camera parameters, TF, subscribers, and publishers.
        """
        rospy.loginfo("Initializing YOLO Traffic Light & Car Detector...")

        # Bridge for ROS <-> OpenCV images
        self.bridge = CvBridge()
        # Load YOLOv8 model (finetuned for traffic lights and cars)
        self.model = YOLO('/home/maxi/team23_i2ros_2025/scripts/traffic_light_detector/runs/detect/train/weights/best.pt')

        # Camera intrinsics (assume pinhole model)
        self.depth_width = 640
        self.depth_height = 480
        self.fov = math.radians(60.0)  # horizontal field of view in radians
        self.fx = self.depth_width / (2 * math.tan(self.fov / 2))
        self.fy = self.fx
        self.cx = self.depth_width / 2
        self.cy = self.depth_height / 2

        # TF2 tools for coordinate transforms
        self.tf_broadcaster = tf2_ros.TransformBroadcaster()
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        # Buffer for temporal smoothing of positions (not used in current logic)
        self.position_buffers = defaultdict(lambda: deque(maxlen=5))

        # Subscribe to RGB and depth images, synchronize them
        rgb_sub = message_filters.Subscriber('/perception/rgb_right_aligned', Image)
        depth_sub = message_filters.Subscriber('/perception/depth_image_float', Image)
        ts = message_filters.ApproximateTimeSynchronizer([rgb_sub, depth_sub], queue_size=10, slop=0.1)
        ts.registerCallback(self.image_callback)

        # Publishers for visualization and status
        self.pub_image = rospy.Publisher('/yolo/traffic_lights/image', Image, queue_size=1)
        self.marker_pub = rospy.Publisher('/yolo/npc_markers', Marker, queue_size=10)
        self.pub_car_positions = rospy.Publisher('/yolo/car_positions', Float32MultiArray, queue_size=10)
        self.pub_traffic_light_status = rospy.Publisher('/yolo/traffic_light_status', Float32MultiArray, queue_size=10)
        self.pub_overlay = rospy.Publisher('/yolo/rgb_depth_overlay', Image, queue_size=1)

    def image_callback(self, rgb_msg, depth_msg):
        """
        Callback for synchronized RGB and depth images.
        Runs YOLO detection, estimates 3D positions, and publishes results.
        """
        try:
            cv_rgb = self.bridge.imgmsg_to_cv2(rgb_msg, 'bgr8')  # Convert ROS image to OpenCV
            cv_depth = self.bridge.imgmsg_to_cv2(depth_msg, '32FC1')
        except Exception as e:
            rospy.logerr(f"cv_bridge error: {e}")
            return

        # Run YOLO detection (only classes 2=car, 9=traffic light)
        results = self.model(cv_rgb, classes=[2, 9], verbose=False)
        detections = results[0].boxes
        annotated_img = results[0].plot()

        car_data = []
        traffic_light_info = []

        if detections is not None and len(detections) > 0:
            for idx, box in enumerate(detections):
                # Extract bounding box and class/confidence
                xyxy = box.xyxy[0].cpu().numpy().astype(int)
                conf = float(box.conf[0])
                cls = int(box.cls[0])

                # Clamp bounding box to image size
                x1, y1, x2, y2 = map(int, xyxy)
                x1, y1 = max(0, x1), max(0, y1)
                x2, y2 = min(self.depth_width - 1, x2), min(self.depth_height - 1, y2)

                # Use lower 50% of bbox for depth, crop 10% at sides
                width = x2 - x1
                height = y2 - y1
                u_start = int(x1 + 0.1 * width)
                u_end = int(x2 - 0.1 * width)
                v_start = int(y1 + 0.5 * height)
                v_end = y2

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

                if cls == 2:
                    self.process_car(idx, X, Y, Z, conf, car_data)
                elif cls == 9:
                    self.process_traffic_light(idx, x1, y1, x2, y2, cv_rgb, X, Y, Z, traffic_light_info)

        # Publish all traffic light info in one message
        if traffic_light_info:
            self.publish_traffic_light_info(traffic_light_info)

        # Publish annotated image and RGB+depth overlay
        self.pub_image.publish(self.bridge.cv2_to_imgmsg(annotated_img, 'bgr8'))
        self.publish_rgb_depth_overlay(cv_rgb, cv_depth)

    def process_car(self, idx, X, Y, Z, conf, car_data):
        """
        Process a detected car: transform to world, publish marker and TF.
        """
        cam_point = PointStamped()
        cam_point.header.frame_id = "OurCar/Sensors/RGBCameraRight"
        cam_point.header.stamp = rospy.Time(0)
        cam_point.point.x, cam_point.point.y, cam_point.point.z = X, Y, Z

        try:
            world_point = self.tf_buffer.transform(cam_point, "world", rospy.Duration(0.1))
        except Exception as e:
            rospy.logwarn(f"TF transform failed: {e}")
            return

        car_id = idx % 8
        mean_x, mean_y, mean_z = world_point.point.x, world_point.point.y, world_point.point.z
        distance = np.linalg.norm([mean_x, mean_y, mean_z])
        car_data.extend([distance, conf, mean_x, mean_y, mean_z])

        # Broadcast TF and marker
        self.broadcast_transform("yolo_car_" + str(idx), mean_x, mean_y)
        self.publish_marker("yolo_car_" + str(idx), mean_x, mean_y, 0.5, 3.0, 3.0, 3.0,
                            self.get_color_by_id(car_id), Marker.CUBE)

    def process_traffic_light(self, idx, x1, y1, x2, y2, cv_rgb, X, Y, Z, status_list):
        """
        Process a detected traffic light: color analysis, status, marker, and info.
        """
        crop = cv_rgb[y1:y2, x1:x2]
        status = 1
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

        rel_x_percent = ((x1 + x2) / 2 - self.cx) / self.cx * 100

        status_list.append({
            'index': float(idx),
            'status': float(status),
            'rel_x_percent': float(rel_x_percent),
            'red_pixels': float(red_pixels),
            'green_pixels': float(green_pixels)
        })

        cam_point = PointStamped()
        cam_point.header.frame_id = "OurCar/Sensors/RGBCameraRight"
        cam_point.header.stamp = rospy.Time(0)
        cam_point.point.x, cam_point.point.y, cam_point.point.z = X, Y, Z

        try:
            world_point = self.tf_buffer.transform(cam_point, "world", rospy.Duration(0.1))
        except Exception as e:
            rospy.logwarn(f"TF transform failed (traffic light): {e}")
            return

        self.publish_marker(f"yolo_traffic_light_{idx}",
                            world_point.point.x, world_point.point.y, world_point.point.z + 2.0,
                            1.0, 1.0, 1.0, color, Marker.SPHERE)

    def publish_traffic_light_info(self, info_list):
        """
        Publish all traffic light status as a single Float32MultiArray and log details.
        """
        msg = Float32MultiArray()
        for entry in info_list:
            msg.data.extend([
                entry['index'],
                entry['status'],
                entry['rel_x_percent'],
                entry['red_pixels'],
                entry['green_pixels']
            ])
            rospy.loginfo(
                f"Traffic light idx={int(entry['index'])} | "
                f"Status={'red' if entry['status']==0 else 'green'} | "
                f"rel_x={entry['rel_x_percent']:.1f}% | "
                f"red={int(entry['red_pixels'])} | green={int(entry['green_pixels'])}"
            )
        self.pub_traffic_light_status.publish(msg)

    def publish_rgb_depth_overlay(self, rgb_img, depth_img):
        """
        Publish an overlay image combining RGB and depth for visualization.
        """
        depth_normalized = np.nan_to_num(depth_img, nan=0.0)
        depth_normalized = cv2.normalize(depth_normalized, None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8)
        depth_colored = cv2.applyColorMap(depth_normalized, cv2.COLORMAP_JET)

        if rgb_img.shape[:2] != depth_colored.shape[:2]:
            depth_colored = cv2.resize(depth_colored, (rgb_img.shape[1], rgb_img.shape[0]))

        overlay = cv2.addWeighted(rgb_img, 0.6, depth_colored, 0.4, 0)
        self.pub_overlay.publish(self.bridge.cv2_to_imgmsg(overlay, 'bgr8'))

    def broadcast_transform(self, child_frame, x, y):
        """
        Broadcast a TF transform for a detected object.
        """
        t = TransformStamped()
        t.header.stamp = rospy.Time.now()
        t.header.frame_id = "world"
        t.child_frame_id = child_frame
        t.transform.translation.x = x
        t.transform.translation.y = y
        t.transform.translation.z = 0.0
        t.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform(t)

    def publish_marker(self, namespace, x, y, z, sx, sy, sz, color, marker_type):
        """
        Publish a visualization marker for RViz.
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

    def get_color_by_id(self, idx):
        """
        Get a unique color for each car by index.
        """
        palette = [
            (0.0, 0.0, 1.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0),
            (1.0, 1.0, 0.0), (1.0, 0.0, 1.0), (0.0, 1.0, 1.0),
            (1.0, 0.5, 0.0), (0.5, 0.0, 1.0)
        ]
        r, g, b = palette[idx % len(palette)]
        return ColorRGBA(r, g, b, 0.8)


if __name__ == '__main__':
    rospy.init_node('yolo_traffic_car_node')
    YoloTrafficAndCarNode()
    rospy.spin()

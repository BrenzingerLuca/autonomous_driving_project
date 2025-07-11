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
import time
from scipy.spatial import distance
import rospkg 
import os


from sensor_msgs.msg import CameraInfo

class YoloTrafficAndCarNode:
    def __init__(self):
        """
        Initialize the YOLO Traffic Light & Car Detector node.
        Sets up model, camera parameters, TF, subscribers, and publishers.
        """
        rospy.loginfo("Initializing YOLO Traffic Light & Car Detector...")

        # CameraInfo subscriber and storage
        self.camera_info = None
        self.fx = None
        self.fy = None
        self.cx = None
        self.cy = None
        rospy.Subscriber('/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraRight/camera_info', CameraInfo, self.camera_info_callback, queue_size=1)

        # Bridge for ROS <-> OpenCV images
        self.bridge = CvBridge()

        #Dynamically locate the model file to avoid hardcoded paths
        # Use rospkg to find the path to our ROS package
        rospack = rospkg.RosPack()
        try:
            package_path = rospack.get_path('perception')
        except rospkg.ResourceNotFound:
            rospy.logerr("ROS package 'perception' not found. Make sure the workspace is sourced.")
            return
        
         # Construct the full path to the model file using the package path
        model_filename = "best.pt"
        model_path = os.path.join(package_path, 'data', 'models', model_filename)
        
        # Load the YOLOv8 model and handle potential errors
        if os.path.exists(model_path):
            self.model = YOLO(model_path)
        else:
            rospy.logerr(f"Model file not found at: {model_path}")
            # The node cannot function without the model, so we might want to shut down or handle it
            return


        # Camera intrinsics (assume pinhole model, will be overwritten by CameraInfo if available)
        self.depth_width = 640
        self.depth_height = 480
        self.fov = math.radians(90.0)  # horizontal field of view in radians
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
        
        # Buffer to track cars over time
        self.tracked_cars = {}
        self.car_id_counter = 0

        # Subscribe to RGB and depth images, synchronize them
        rgb_sub = message_filters.Subscriber('/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraRight/image_raw', Image)
        depth_sub = message_filters.Subscriber('/perception/depth_image_aligned', Image)
        ts = message_filters.ApproximateTimeSynchronizer([rgb_sub, depth_sub], queue_size=10, slop=0.1)
        ts.registerCallback(self.image_callback)

        # Publishers for visualization and status
        self.pub_image = rospy.Publisher('/yolo/traffic_lights/image', Image, queue_size=1)
        self.marker_pub = rospy.Publisher('/yolo/npc_markers', Marker, queue_size=10)
        self.pub_car_positions = rospy.Publisher('/yolo/car_positions', Float32MultiArray, queue_size=10)
        self.pub_traffic_light_status = rospy.Publisher('/yolo/traffic_light_status', Float32MultiArray, queue_size=10)
        self.pub_overlay = rospy.Publisher('/yolo/rgb_depth_overlay', Image, queue_size=1)

    def camera_info_callback(self, msg):
        """Store the latest CameraInfo message and update intrinsics, resolution, and FOV if available."""
        self.camera_info = msg
        self.fx = msg.K[0]
        self.fy = msg.K[4]
        self.cx = msg.K[2]
        self.cy = msg.K[5]
        # Update resolution
        self.depth_width = msg.width
        self.depth_height = msg.height
        # Try to compute horizontal FOV if possible (fx = width/(2*tan(fov/2)))
        if self.fx and self.depth_width:
            self.fov = 2 * math.atan(self.depth_width / (2 * self.fx))
        else:
            self.fov = None
        rospy.loginfo(f"CameraInfo received: fx={self.fx}, fy={self.fy}, cx={self.cx}, cy={self.cy}, width={self.depth_width}, height={self.depth_height}, fov(deg)={math.degrees(self.fov) if self.fov else 'unknown'}")
    
    def get_bbox_depth_region(self, x1, y1, x2, y2, mode="car"):
        """
        Get the region of the bounding box to use for depth extraction.
        For cars, use the lower 50% and crop 10% at the sides.
        For traffic lights, you can easily change the region here:
        """
        width = x2 - x1
        height = y2 - y1
        if mode == "car":
            # Use lower 50% and crop 10% from each side
            u_start = int(x1 + 0.1 * width)
            u_end = int(x2 - 0.1 * width)
            v_start = int(y1 + 0.5 * height)
            v_end = y2
        elif mode == "traffic_light":
            # To use the inner 60% horizontally (crop 20% from each side):
            u_start = int(x1 + 0.2 * width)  # 20% from left
            u_end = int(x2 - 0.2 * width)    # 20% from right
            v_start = int(y1 + 0.2 * height)  # 10% from top
            v_end = int(y2 - 0.2 * height)    # 10% from bottom

        else:
            # Default to full bbox
            u_start = x1
            u_end = x2
            v_start = y1
            v_end = y2
        return u_start, u_end, v_start, v_end
    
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

                # Select region for depth extraction based on object type
                if cls == 2:
                    u_start, u_end, v_start, v_end = self.get_bbox_depth_region(x1, y1, x2, y2, mode="car")
                elif cls == 9:
                    u_start, u_end, v_start, v_end = self.get_bbox_depth_region(x1, y1, x2, y2, mode="traffic_light")
                else:
                    u_start, u_end, v_start, v_end = self.get_bbox_depth_region(x1, y1, x2, y2)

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
    
    def track_cars(self, new_position):
        """
        Match a new car position to an existing car ID using nearest-neighbor matching.
        Returns the matched ID or a new ID.
        """
        threshold = 2.0  # Max distance in meters to consider the same car
        best_match = None
        min_dist = float('inf')

        for car_id, history in self.tracked_cars.items():
            if not history:
                continue
            last_time, last_x, last_y, last_z = history[-1]
            dist = distance.euclidean((last_x, last_y, last_z), new_position)
            if dist < min_dist and dist < threshold:
                best_match = car_id
                min_dist = dist

        if best_match is not None:
            return best_match
        else:
            self.car_id_counter += 1
            return self.car_id_counter

    def compute_direction_and_speed(self, car_id):
        """
        Compute speed and direction for a tracked car using its history.
        Uses a moving average over the last N positions for robustness.
        """
        history = self.tracked_cars[car_id]
        N = min(5, len(history))
        if N < 2:
            return 0.0, (0.0, 0.0, 0.0)

        # Use oldest and newest in the window for delta
        t1, x1, y1, z1 = history[-N]
        t2, x2, y2, z2 = history[-1]
        dt = t2 - t1
        if dt <= 0.01:
            return 0.0, (0.0, 0.0, 0.0)

        dx, dy, dz = x2 - x1, y2 - y1, z2 - z1
        speed = distance.euclidean((x1, y1, z1), (x2, y2, z2)) / dt
        direction = (dx / dt, dy / dt, dz / dt)

        # If speed is very small, treat as zero to avoid jitter
        if speed < 0.1:
            speed = 0.0
            direction = (0.0, 0.0, 0.0)
        return speed, direction

    def process_car(self, idx, X, Y, Z, conf, car_data):
        """
        Process a detected car: transform to world, track over time, publish markers and speed.
        Uses median of last N positions for visualization to reduce jitter.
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

        wx, wy, wz = world_point.point.x, world_point.point.y, world_point.point.z

        # Tracking logic
        now = time.time()
        position = (wx, wy, wz)
        car_id = self.track_cars(position)
        if car_id not in self.tracked_cars:
            self.tracked_cars[car_id] = deque(maxlen=10)
        self.tracked_cars[car_id].append((now, wx, wy, wz))

        # Use median of last N positions for visualization
        N = min(5, len(self.tracked_cars[car_id]))
        pos_array = np.array([[x, y, z] for (_, x, y, z) in list(self.tracked_cars[car_id])[-N:]])
        med_x, med_y, med_z = np.median(pos_array, axis=0)

        # Calculate speed and direction (weiterhin über Zeitfenster)
        speed, direction = self.compute_direction_and_speed(car_id)

        # Logging (optional)
        rospy.loginfo(f"[Car {car_id}] Speed: {speed:.2f} m/s | Direction: dx={direction[0]:.2f}, dy={direction[1]:.2f}")

        # Store car data
        distance_from_origin = np.linalg.norm([med_x, med_y, med_z])
        car_data.extend([distance_from_origin, conf, med_x, med_y, med_z, speed])

        # TF and marker (auf geglätteter Position)
        self.broadcast_transform("yolo_car_" + str(car_id), med_x, med_y)
        self.publish_marker("yolo_car_" + str(car_id), med_x, med_y, 0.5, 3.0, 3.0, 3.0,
                            self.get_color_by_id(car_id), Marker.CUBE)

        # Direction arrow visualization (auf geglätteter Position)
        arrow_length = min(speed * 1.5, 10.0)  # limit max arrow length
        arrow_end_x = med_x + direction[0] * arrow_length
        arrow_end_y = med_y + direction[1] * arrow_length
        arrow_end_z = med_z + direction[2] * arrow_length

        arrow_marker = Marker()
        arrow_marker.header.frame_id = "world"
        arrow_marker.header.stamp = rospy.Time.now()
        arrow_marker.ns = "car_arrows"
        arrow_marker.id = car_id
        arrow_marker.type = Marker.ARROW
        arrow_marker.action = Marker.ADD
        arrow_marker.scale.x = 0.3  # shaft diameter
        arrow_marker.scale.y = 0.5  # head diameter
        arrow_marker.scale.z = 0.5  # head length
        arrow_marker.color = self.get_color_by_id(car_id)
        arrow_marker.color.a = 1.0

        from geometry_msgs.msg import Point
        arrow_marker.points = [
            Point(x=med_x, y=med_y, z=med_z + 1.0),
            Point(x=arrow_end_x, y=arrow_end_y, z=arrow_end_z + 1.0)
        ]
        # Set orientation to identity quaternion (w=1.0)
        arrow_marker.pose.orientation.x = 0.0
        arrow_marker.pose.orientation.y = 0.0
        arrow_marker.pose.orientation.z = 0.0
        arrow_marker.pose.orientation.w = 1.0
        self.marker_pub.publish(arrow_marker)


    def process_traffic_light(self, idx, x1, y1, x2, y2, cv_rgb, X, Y, Z, status_list):
        """
        Process a detected traffic light: color analysis, status, marker, and info.
        """
        # Crop the detected traffic light region from the RGB image
        crop = cv_rgb[y1:y2, x1:x2]
        status = 1  # Default: green light
        color = ColorRGBA(0.0, 1.0, 0.0, 0.9)  # Default marker color: green
        red_pixels = green_pixels = 0  # Initialize pixel counters

        if crop.size > 0:
            # Convert cropped image to HSV color space for color detection
            hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
            # Create a mask for red pixels (two ranges for red in HSV)
            mask_red = cv2.inRange(hsv, np.array([0, 70, 50]), np.array([10, 255, 255])) | \
                       cv2.inRange(hsv, np.array([160, 70, 50]), np.array([180, 255, 255]))
            # Create a mask for green pixels
            mask_green = cv2.inRange(hsv, np.array([40, 70, 50]), np.array([90, 255, 255]))
            # Count the number of red and green pixels in the crop
            red_pixels = int(np.count_nonzero(mask_red))
            green_pixels = int(np.count_nonzero(mask_green))
            # If enough red pixels are detected, set status to red
            if red_pixels >= 5:
                status = 0
                color = ColorRGBA(1.0, 0.0, 0.0, 0.9)  # Marker color: red

        # Calculate the horizontal position of the traffic light relative to the camera center (percentage)
        rel_x_percent = ((x1 + x2) / 2 - self.cx) / self.cx * 100

        # Store traffic light info for publishing and logging
        status_list.append({
            'index': float(idx),
            'status': float(status),
            'rel_x_percent': float(rel_x_percent),
            'red_pixels': float(red_pixels),
            'green_pixels': float(green_pixels)
        })

        # Create a PointStamped in the camera frame for the detected traffic light's 3D position
        cam_point = PointStamped()
        cam_point.header.frame_id = "OurCar/Sensors/RGBCameraRight"
        cam_point.header.stamp = rospy.Time(0)
        cam_point.point.x, cam_point.point.y, cam_point.point.z = X, Y, Z

        try:
            # Transform the traffic light's position from camera frame to world frame
            world_point = self.tf_buffer.transform(cam_point, "world", rospy.Duration(0.1))
        except Exception as e:
            rospy.logwarn(f"TF transform failed (traffic light): {e}")
            return

        # Publish a sphere marker in RViz to visualize the traffic light's position (elevated by 2m)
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
        !!!REMOVE when alignment is done properly!!!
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

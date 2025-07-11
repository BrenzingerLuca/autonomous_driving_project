#!/usr/bin/env python3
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
        rospy.loginfo("YOLO Traffic Light & Car Detector initializing...")
        self.bridge = CvBridge()
        # Make model path portable: Try ROS param, then environment variable, then fallback to relative default
        model_path = rospy.get_param("~yolo_model_path", None)
        if model_path is None:
            import os
            model_path = os.environ.get("YOLO_MODEL_PATH", None)
        if model_path is None:
            # Fallback: use relative default path
            model_path = "runs/detect/train/weights/best.pt"
        rospy.loginfo(f"Loading YOLO model from: {model_path}")
        self.model = YOLO(model_path)

        self.depth_width = 640
        self.depth_height = 480
        self.fov = math.radians(90.0)
        self.fx = self.depth_width / (2 * math.tan(self.fov / 2))
        self.fy = self.fx
        self.cx = self.depth_width / 2
        self.cy = self.depth_height / 2

        self.tf_broadcaster = tf2_ros.TransformBroadcaster()
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        self.position_buffers = defaultdict(lambda: deque(maxlen=5))

        rgb_sub = message_filters.Subscriber('/perception/rgb_right_aligned', Image)
        depth_sub = message_filters.Subscriber('/perception/depth_image_float', Image)
        ts = message_filters.ApproximateTimeSynchronizer([rgb_sub, depth_sub], 10, 0.1)
        ts.registerCallback(self.image_callback)

        self.pub_image = rospy.Publisher('/yolo/traffic_lights/image', Image, queue_size=1)
        self.marker_pub = rospy.Publisher('/yolo/npc_markers', Marker, queue_size=10)
        self.pub_car_positions = rospy.Publisher('/yolo/car_positions', Float32MultiArray, queue_size=10)
        self.pub_traffic_light_status = rospy.Publisher('/yolo/traffic_light_status', Float32MultiArray, queue_size=10)

    def image_callback(self, rgb_msg, depth_msg):
        try:
            cv_rgb = self.bridge.imgmsg_to_cv2(rgb_msg, 'bgr8')
            cv_depth = self.bridge.imgmsg_to_cv2(depth_msg, '32FC1')
        except Exception as e:
            rospy.logerr(f"cv_bridge error: {e}")
            return

        results = self.model(cv_rgb, classes=[2, 9], verbose=False)
        detections = results[0].boxes
        annotated = results[0].plot()

        if detections is not None and len(detections) > 0:
            car_data = []
            traffic_light_status = []  # Liste von Dicts für Übersichtlichkeit
            for idx, box in enumerate(detections):
                xyxy = box.xyxy[0].cpu().numpy().astype(int)
                conf = float(box.conf[0])
                cls = int(box.cls[0])

                x1, y1, x2, y2 = xyxy
                x1, y1 = max(0, x1), max(0, y1)
                x2, y2 = min(self.depth_width - 1, x2), min(self.depth_height - 1, y2)

                # Untere 50% der BBox, von den Seiten je 10% abziehen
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
                        if np.isnan(z) or z <= 0.1 or z == 0.0:
                            continue
                        x = (u - self.cx) * z / self.fx
                        y = (v - self.cy) * z / self.fy
                        points_3d.append((x, y, z))

                if len(points_3d) < 4:
                    rospy.logwarn("Nicht genug gültige Tiefenpunkte im unteren Bereich")
                    continue

                X, Y, Z = np.median(points_3d, axis=0)

                if cls == 2:  # Car
                    # ...existing code for car...
                    cam_point = PointStamped()
                    cam_point.header.frame_id = "OurCar/Sensors/RGBCameraRight"
                    cam_point.header.stamp = rospy.Time(0)
                    cam_point.point.x = X
                    cam_point.point.y = Y
                    cam_point.point.z = Z
                    try:
                        world_point = self.tf_buffer.transform(cam_point, "world", rospy.Duration(0.1))
                    except Exception as e:
                        rospy.logwarn(f"TF transform failed: {e}")
                        continue
                    car_id = idx % 8
                    mean_x, mean_y, mean_z = world_point.point.x, world_point.point.y, world_point.point.z
                    distance = np.linalg.norm([mean_x, mean_y, mean_z])
                    car_data.extend([distance, conf, mean_x, mean_y, mean_z])
                    t = TransformStamped()
                    t.header.stamp = rospy.Time.now()
                    t.header.frame_id = "world"
                    t.child_frame_id = f"yolo_car_{idx}"
                    t.transform.translation.x = mean_x
                    t.transform.translation.y = mean_y
                    t.transform.translation.z = 0.0
                    t.transform.rotation.w = 1.0
                    self.tf_broadcaster.sendTransform(t)
                    marker = Marker()
                    marker.header.frame_id = "world"
                    marker.header.stamp = rospy.Time.now()
                    marker.ns = f"yolo_car_{idx}"
                    marker.id = 0
                    marker.type = Marker.CUBE
                    marker.action = Marker.ADD
                    marker.pose.position.x = mean_x
                    marker.pose.position.y = mean_y
                    marker.pose.position.z = 0.5
                    marker.pose.orientation.w = 1.0
                    marker.scale.x = 3.0
                    marker.scale.y = 3.0
                    marker.scale.z = 3.0
                    color_palette = [
                        (0.0, 0.0, 1.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0),
                        (1.0, 1.0, 0.0), (1.0, 0.0, 1.0), (0.0, 1.0, 1.0),
                        (1.0, 0.5, 0.0), (0.5, 0.0, 1.0),
                    ]
                    r, g, b = color_palette[car_id]
                    marker.color = ColorRGBA(r, g, b, 0.8)
                    marker.lifetime = rospy.Duration(1)
                    self.marker_pub.publish(marker)

                elif cls == 9:  # Traffic Light
                    crop = cv_rgb[y1:y2, x1:x2]
                    color = ColorRGBA(0.0, 1.0, 0.0, 0.9)  # Default: grün
                    status = 1  # 0=rot, 1=gruen
                    red_pixels = 0
                    green_pixels = 0
                    if crop.size > 0:
                        crop_rgb = cv2.cvtColor(crop, cv2.COLOR_BGR2RGB)
                        hsv = cv2.cvtColor(crop_rgb, cv2.COLOR_RGB2HSV)
                        lower_red1 = np.array([0, 70, 50])
                        upper_red1 = np.array([10, 255, 255])
                        lower_red2 = np.array([160, 70, 50])
                        upper_red2 = np.array([180, 255, 255])
                        mask_red1 = cv2.inRange(hsv, lower_red1, upper_red1)
                        mask_red2 = cv2.inRange(hsv, lower_red2, upper_red2)
                        mask_red = cv2.bitwise_or(mask_red1, mask_red2)
                        lower_green = np.array([40, 70, 50])
                        upper_green = np.array([90, 255, 255])
                        mask_green = cv2.inRange(hsv, lower_green, upper_green)
                        red_pixels = int(np.count_nonzero(mask_red))
                        green_pixels = int(np.count_nonzero(mask_green))
                        if red_pixels >= 5:
                            color = ColorRGBA(1.0, 0.0, 0.0, 0.9)
                            status = 0
                    bbox_center_x = (x1 + x2) / 2.0
                    img_center_x = self.depth_width / 2.0
                    rel_x = (bbox_center_x - img_center_x) / img_center_x
                    rel_x_percent = rel_x * 100.0
                    # Sammle alle Ampel-Infos als Dict
                    traffic_light_status.append({
                        'index': float(idx),
                        'status': float(status),
                        'rel_x_percent': float(rel_x_percent),
                        'red_pixels': float(red_pixels),
                        'green_pixels': float(green_pixels)
                    })
                    cam_point = PointStamped()
                    cam_point.header.frame_id = "OurCar/Sensors/RGBCameraRight"
                    cam_point.header.stamp = rospy.Time(0)
                    cam_point.point.x = X
                    cam_point.point.y = Y
                    cam_point.point.z = Z
                    try:
                        world_point = self.tf_buffer.transform(cam_point, "world", rospy.Duration(0.1))
                    except Exception as e:
                        rospy.logwarn(f"TF transform failed (traffic light): {e}")
                        continue
                    marker = Marker()
                    marker.header.frame_id = "world"
                    marker.header.stamp = rospy.Time.now()
                    marker.ns = f"yolo_traffic_light_{idx}"
                    marker.id = 0
                    marker.type = Marker.SPHERE
                    marker.action = Marker.ADD
                    marker.pose.position.x = world_point.point.x
                    marker.pose.position.y = world_point.point.y
                    marker.pose.position.z = world_point.point.z + 2.0
                    marker.pose.orientation.w = 1.0
                    marker.scale.x = 1.0
                    marker.scale.y = 1.0
                    marker.scale.z = 1.0
                    marker.color = color
                    marker.lifetime = rospy.Duration(1)
                    self.marker_pub.publish(marker)

            # Nach der Schleife: Publishe alle Ampel-Infos gesammelt in einer Nachricht
            if traffic_light_status:
                # Für Übersichtlichkeit: publish als Array mit Label-Header
                # Reihenfolge: [index, status, rel_x_percent, red_pixels, green_pixels, ...] + Header als String
                status_msg = Float32MultiArray()
                flat_data = []
                for entry in traffic_light_status:
                    flat_data.extend([
                        entry['index'],
                        entry['status'],
                        entry['rel_x_percent'],
                        entry['red_pixels'],
                        entry['green_pixels']
                    ])
                status_msg.data = flat_data
                # Logge die Werte mit Bezeichnungen für Übersicht
                for entry in traffic_light_status:
                    rospy.loginfo(f"Ampel idx={int(entry['index'])} | Status={'rot' if entry['status']==0 else 'gruen'} | rel_x={entry['rel_x_percent']:.1f}% | rot={int(entry['red_pixels'])} | gruen={int(entry['green_pixels'])}")
                self.pub_traffic_light_status.publish(status_msg)

        img_msg = self.bridge.cv2_to_imgmsg(annotated, 'bgr8')
        self.pub_image.publish(img_msg)

        # ---------- Publish RGB + Depth Overlay ----------
        depth_display = np.nan_to_num(cv_depth, nan=0.0, posinf=0.0, neginf=0.0)
        depth_display = cv2.normalize(depth_display, None, 0, 255, cv2.NORM_MINMAX)
        depth_display = depth_display.astype(np.uint8)
        depth_color = cv2.applyColorMap(depth_display, cv2.COLORMAP_JET)

        # Resize depth image to RGB size if needed
        if cv_rgb.shape[:2] != depth_color.shape[:2]:
            depth_color = cv2.resize(depth_color, (cv_rgb.shape[1], cv_rgb.shape[0]))

        overlay = cv2.addWeighted(cv_rgb, 0.6, depth_color, 0.4, 0)
        overlay_msg = self.bridge.cv2_to_imgmsg(overlay, 'bgr8')
        if not hasattr(self, 'pub_overlay'):
            self.pub_overlay = rospy.Publisher('/yolo/rgb_depth_overlay', Image, queue_size=1)
        self.pub_overlay.publish(overlay_msg)

        # Optional: still show with OpenCV for debug
        # cv2.imshow("RGB + Depth Overlay", overlay)
        # cv2.waitKey(1)


if __name__ == '__main__':
    rospy.init_node('yolo_traffic_car_node')
    YoloTrafficAndCarNode()
    rospy.spin()

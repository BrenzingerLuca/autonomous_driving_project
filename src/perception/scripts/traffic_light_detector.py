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
        self.model = YOLO('/home/maxi/team23_i2ros_2025/scripts/traffic_light_detector/runs/detect/train2/weights/best.pt')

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
                    rospy.loginfo(f"Car | Conf: {conf:.2%} | Kamera: X={X:.2f}, Y={Y:.2f}, Z={Z:.2f}")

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
                    # Keine Mittelung/Smoothing mehr, nur aktuelle Position
                    mean_x, mean_y, mean_z = world_point.point.x, world_point.point.y, world_point.point.z
                    distance = np.linalg.norm([mean_x, mean_y, mean_z])
                    car_data.extend([distance, conf, mean_x, mean_y, mean_z])

                    # TF-Frame senden
                    t = TransformStamped()
                    t.header.stamp = rospy.Time.now()
                    t.header.frame_id = "world"
                    t.child_frame_id = f"yolo_car_{idx}"
                    t.transform.translation.x = mean_x
                    t.transform.translation.y = mean_y
                    t.transform.translation.z = 0.0
                    t.transform.rotation.w = 1.0
                    self.tf_broadcaster.sendTransform(t)

                    # RViz Marker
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

            if car_data:
                msg = Float32MultiArray()
                msg.data = car_data
                self.pub_car_positions.publish(msg)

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

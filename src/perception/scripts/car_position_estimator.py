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
from perception.msg import BoundingBoxes
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray, ColorRGBA
from cv_bridge import CvBridge
import numpy as np
import math
import message_filters
from geometry_msgs.msg import TransformStamped, PointStamped
from visualization_msgs.msg import Marker
import tf2_ros
import tf2_geometry_msgs
import time

class CarPositionEstimatorNode:
    def __init__(self):
        rospy.loginfo("Initializing Car Position Estimator Node...")
        # Camera intrinsics (default, can be updated from CameraInfo if needed)
        self.depth_width = 640
        self.depth_height = 480
        self.fov = math.radians(90.0)
        self.fx = self.depth_width / (2 * math.tan(self.fov / 2))
        self.fy = self.fx
        self.cx = self.depth_width / 2
        self.cy = self.depth_height / 2
        self.bridge = CvBridge()
        # TF2 tools
        self.tf_broadcaster = tf2_ros.TransformBroadcaster()
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        # Publishers
        self.marker_pub = rospy.Publisher('/perception/car_position_detector/car_markers', Marker, queue_size=10)
        self.pub_car_positions = rospy.Publisher('/perception/car_position_detector/yolo/car_positions', Float32MultiArray, queue_size=10)
        # Subscribe to detection and depth topics, synchronize
        det_sub = message_filters.Subscriber('/perception/object_detector/detections', BoundingBoxes)
        depth_sub = message_filters.Subscriber('/perception/depth_image_float', Image)
        ts = message_filters.ApproximateTimeSynchronizer([det_sub, depth_sub], queue_size=10, slop=0.1)
        ts.registerCallback(self.synced_callback)
         # Tracking cars over time for direction/speed
        self.tracked_cars = {}

    def synced_callback(self, det_msg, depth_msg):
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
            if len(points_3d) < 4:
                rospy.logwarn("Insufficient valid depth points for 3D estimation.")
                continue
            X, Y, Z = np.median(points_3d, axis=0)
            self.process_car(i // 6, X, Y, Z, conf / 1000.0, car_data)

        msg = Float32MultiArray()
        msg.data = car_data
        self.pub_car_positions.publish(msg)

    def process_car(self, idx, X, Y, Z, conf, car_data):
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
        car_id = idx % 8

        if car_id not in self.tracked_cars:
            from collections import deque
            self.tracked_cars[car_id] = deque(maxlen=10)
        self.tracked_cars[car_id].append((now, wx, wy, wz))

        # Glättung der Position
        N = min(5, len(self.tracked_cars[car_id]))
        pos_array = np.array([[x, y, z] for (_, x, y, z) in list(self.tracked_cars[car_id])[-N:]])
        med_x, med_y, med_z = np.median(pos_array, axis=0)

        # Geschwindigkeit und Richtung
        speed, direction = self.compute_direction_and_speed(car_id)
        distance_from_origin = np.linalg.norm([med_x, med_y, med_z])
        car_data.extend([distance_from_origin, conf, med_x, med_y, med_z, speed])

        self.broadcast_transform("yolo_car_" + str(car_id), med_x, med_y)
        self.publish_marker("yolo_car_" + str(car_id), med_x, med_y, 0.5, 3.0, 3.0, 3.0,
                            self.get_color_by_id(car_id), Marker.CUBE)

        # Richtungspfeil (Arrow)
        arrow_length = min(speed * 1.5, 10.0)
        arrow_end_x = med_x + direction[0] * arrow_length
        arrow_end_y = med_y + direction[1] * arrow_length
        arrow_end_z = med_z + direction[2] * arrow_length

        from geometry_msgs.msg import Point
        arrow_marker = Marker()
        arrow_marker.header.frame_id = "world"
        arrow_marker.header.stamp = rospy.Time.now()
        arrow_marker.ns = "car_arrows"
        arrow_marker.id = car_id
        arrow_marker.type = Marker.ARROW
        arrow_marker.action = Marker.ADD
        arrow_marker.scale.x = 0.3
        arrow_marker.scale.y = 0.5
        arrow_marker.scale.z = 0.5
        arrow_marker.color = self.get_color_by_id(car_id)
        arrow_marker.color.a = 1.0
        arrow_marker.points = [
            Point(x=med_x, y=med_y, z=med_z + 1.0),
            Point(x=arrow_end_x, y=arrow_end_y, z=arrow_end_z + 1.0)
        ]
        arrow_marker.pose.orientation.w = 1.0
        self.marker_pub.publish(arrow_marker)


    def broadcast_transform(self, child_frame, x, y):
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
        palette = [
            (0.0, 0.0, 1.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0),
            (1.0, 1.0, 0.0), (1.0, 0.0, 1.0), (0.0, 1.0, 1.0),
            (1.0, 0.5, 0.0), (0.5, 0.0, 1.0)
        ]
        r, g, b = palette[idx % len(palette)]
        return ColorRGBA(r, g, b, 0.8)
    
    def compute_direction_and_speed(self, car_id):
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

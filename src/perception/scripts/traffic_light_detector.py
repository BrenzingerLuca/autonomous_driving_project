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
from std_msgs.msg import ColorRGBA
from geometry_msgs.msg import PointStamped
import tf2_geometry_msgs

class YoloTrafficAndCarNode:
    def __init__(self):
        rospy.loginfo("YOLO Traffic Light & Car Detector initializing...")
        self.bridge = CvBridge()
        self.model = YOLO('yolov8n.pt')

        # Camera intrinsics for 640x480 and 90° FOV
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

        # Subscribers
        rgb_sub = message_filters.Subscriber('/perception/rgb_right_aligned', Image)
        depth_sub = message_filters.Subscriber('/perception/depth_image_float', Image)
        ts = message_filters.ApproximateTimeSynchronizer([rgb_sub, depth_sub], 10, 0.1)
        ts.registerCallback(self.image_callback)

        # Publishers
        self.pub_image = rospy.Publisher('/yolo/traffic_lights/image', Image, queue_size=1)
        self.marker_pub = rospy.Publisher('/yolo/npc_markers', Marker, queue_size=10)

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
            for idx, box in enumerate(detections):
                xyxy = box.xyxy[0].cpu().numpy().astype(int)
                conf = float(box.conf[0])
                cls = int(box.cls[0])

                x1, y1, x2, y2 = xyxy
                u = (x1 + x2) // 2
                v = (y1 + y2) // 2

                Z = float(cv_depth[v, u])
                if np.isnan(Z) or Z <= 0.0:
                    rospy.logwarn("Invalid depth value at detection")
                    continue

                X = (u - self.cx) * Z / self.fx
                Y = (v - self.cy) * Z / self.fy

                if cls == 2:  # Car
                    rospy.loginfo(f"Car | Conf: {conf:.2%} | Camera Pos: X={X:.2f}, Y={Y:.2f}, Z={Z:.2f}")

                    # Create point in camera frame
                    cam_point = PointStamped()
                    cam_point.header.frame_id = "OurCar/Sensors/RGBCameraRight"
                    cam_point.header.stamp = rospy.Time(0)
                    cam_point.point.x = X
                    cam_point.point.y = Y
                    cam_point.point.z = Z

                    try:
                        # Transform to world frame
                        world_point = self.tf_buffer.transform(cam_point, "world", rospy.Duration(0.1))
                    except Exception as e:
                        rospy.logwarn(f"TF transform failed: {e}")
                        continue

                    # Publish TF frame (optional)
                    t = TransformStamped()
                    t.header.stamp = rospy.Time.now()
                    t.header.frame_id = "world"
                    t.child_frame_id = f"OurCar"
                    t.transform.translation.x = world_point.point.x
                    t.transform.translation.y = world_point.point.y
                    t.transform.translation.z = 0.0  # For 2D map

                    t.transform.rotation.w = 1.0
                    self.tf_broadcaster.sendTransform(t)

                    # Publish RViz Marker
                    marker = Marker()
                    marker.header.frame_id = "world"
                    marker.header.stamp = rospy.Time.now()
                    marker.ns = "yolo_cars"
                    marker.id = idx
                    marker.type = Marker.CUBE
                    marker.action = Marker.ADD
                    marker.pose.position.x = world_point.point.x
                    marker.pose.position.y = world_point.point.y
                    marker.pose.position.z = 0.5
                    marker.pose.orientation.w = 1.0
                    marker.scale.x = 4.0
                    marker.scale.y = 4.0
                    marker.scale.z = 4.0
                    marker.color = ColorRGBA(0.0, 0.0, 1.0, 0.8)  # Blue
                    marker.lifetime = rospy.Duration(1.0)
                    self.marker_pub.publish(marker)

        # Publish annotated image
        img_msg = self.bridge.cv2_to_imgmsg(annotated, 'bgr8')
        self.pub_image.publish(img_msg)

if __name__ == '__main__':
    rospy.init_node('yolo_traffic_car_node')
    YoloTrafficAndCarNode()
    rospy.spin()

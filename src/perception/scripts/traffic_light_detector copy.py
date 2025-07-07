import rospy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from ultralytics import YOLO
import cv2
import numpy as np
import math
import message_filters

class YoloTrafficAndCarNode:
    def __init__(self):
        rospy.loginfo("YOLO Traffic Light & Car Detector initializing...")
        self.bridge = CvBridge()
        self.model = YOLO('yolov8n.pt')  # Alternativ yolov8s.pt

        # Kamera-Parameter (für 640x480 bei 90° FOV)
        self.depth_width = 640
        self.depth_height = 480
        self.fov = math.radians(90.0)
        self.fx = self.depth_width / (2 * math.tan(self.fov / 2))
        self.fy = self.fx
        self.cx = self.depth_width / 2
        self.cy = self.depth_height / 2

        # Synchronisierte Topics
        rgb_sub = message_filters.Subscriber('/perception/rgb_right_aligned', Image)
        depth_sub = message_filters.Subscriber('/perception/depth_image_float', Image)
        ts = message_filters.ApproximateTimeSynchronizer([rgb_sub, depth_sub], 10, 0.1)
        ts.registerCallback(self.image_callback)

        self.pub_image = rospy.Publisher('/yolo/traffic_lights/image', Image, queue_size=1)

    def image_callback(self, rgb_msg, depth_msg):
        try:
            cv_rgb = self.bridge.imgmsg_to_cv2(rgb_msg, 'bgr8')
            cv_depth = self.bridge.imgmsg_to_cv2(depth_msg, '32FC1')
        except Exception as e:
            rospy.logerr(f"cv_bridge error: {e}")
            return

        # Erkenne Klasse 2 (Auto) und 9 (Ampel)
        results = self.model(cv_rgb, classes=[2, 9], verbose=False)
        detections = results[0].boxes

        if detections is not None and len(detections) > 0:
            annotated = results[0].plot()

            for box in detections:
                xyxy = box.xyxy[0].cpu().numpy().astype(int)
                confidence_yolo = float(box.conf[0])
                class_id = int(box.cls[0])

                x1, y1, x2, y2 = xyxy
                u = (x1 + x2) // 2
                v = (y1 + y2) // 2

                Z = float(cv_depth[v, u])
                if np.isnan(Z) or Z <= 0.0:
                    rospy.logwarn("Invalid depth value at detection")
                    continue

                X = (u - self.cx) * Z / self.fx
                Y = (v - self.cy) * Z / self.fy

                if class_id == 9:  # Traffic light
                    traffic_light_roi = cv_rgb[y1:y2, x1:x2]
                    hsv = cv2.cvtColor(traffic_light_roi, cv2.COLOR_BGR2HSV)

                    lower_red1 = np.array([0, 70, 50])
                    upper_red1 = np.array([10, 255, 255])
                    lower_red2 = np.array([170, 70, 50])
                    upper_red2 = np.array([180, 255, 255])
                    red_mask = cv2.inRange(hsv, lower_red1, upper_red1) | cv2.inRange(hsv, lower_red2, upper_red2)

                    red_pixel_count = cv2.countNonZero(red_mask)
                    total_pixels = traffic_light_roi.shape[0] * traffic_light_roi.shape[1]
                    red_percentage = (red_pixel_count / total_pixels) * 100 if total_pixels > 0 else 0

                    if red_pixel_count > 5:
                        red_confidence = min(100, int(red_percentage))
                        rospy.loginfo(
                            f"🚦 RED Traffic Light | Conf: {red_confidence}% | YOLO: {confidence_yolo:.2%} | Pos: X={X:.2f}, Y={Y:.2f}, Z={Z:.2f}"
                        )
                    else:
                        rospy.loginfo(
                            f"🚦 Traffic Light (YOLO: {confidence_yolo:.2%}), but RED not confirmed | Pos: X={X:.2f}, Y={Y:.2f}, Z={Z:.2f}"
                        )

                elif class_id == 2:  # Car
                    rospy.loginfo(
                        f"🚗 Car detected | YOLO: {confidence_yolo:.2%} | Pos: X={X:.2f}, Y={Y:.2f}, Z={Z:.2f}"
                    )

            img_msg = self.bridge.cv2_to_imgmsg(annotated, 'bgr8')
            self.pub_image.publish(img_msg)
        else:
            rospy.loginfo("No traffic lights or cars detected.")

if __name__ == '__main__':
    rospy.init_node('yolo_traffic_car_node')
    YoloTrafficAndCarNode()
    rospy.spin()

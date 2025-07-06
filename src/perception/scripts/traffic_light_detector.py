#!/usr/bin/env python3
import rospy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from ultralytics import YOLO
import cv2

class YoloTrafficNode:
    def __init__(self):
        rospy.loginfo("🔍 YOLO Traffic Light Detector initializing...")
        self.bridge = CvBridge()
        self.model = YOLO('yolov8n.pt')  # oder dein eigenes .pt Modell
        self.model.classes = [9]  # Klasse 9 ist in COCO: 'traffic light'
        self.sub = rospy.Subscriber('/perception/rgb_right_aligned', Image, self.image_callback)
        self.pub = rospy.Publisher('/yolo/traffic_lights/image', Image, queue_size=1)

    def image_callback(self, msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:
            rospy.logerr(f"❌ cv_bridge error: {e}")
            return

        results = self.model(cv_image, verbose=False)
        detections = results[0].boxes
        if detections is not None and len(detections) > 0:
            rospy.loginfo(f"🚦 {len(detections)} traffic light(s) detected.")
            annotated = results[0].plot()
            img_msg = self.bridge.cv2_to_imgmsg(annotated, 'bgr8')
            self.pub.publish(img_msg)
        else:
            rospy.loginfo("🚫 No traffic lights detected.")

if __name__ == '__main__':
    rospy.init_node('yolo_traffic_node')
    YoloTrafficNode()
    rospy.spin()

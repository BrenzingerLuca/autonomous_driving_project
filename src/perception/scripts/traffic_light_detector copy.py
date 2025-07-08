import rospy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from ultralytics import YOLO
import cv2
import numpy as np

class YoloTrafficNode:
    def __init__(self):
        rospy.loginfo("YOLO Traffic Light Detector initializing...")
        self.bridge = CvBridge()
        self.model = YOLO('yolov8n.pt')
        self.sub = rospy.Subscriber('/perception/rgb_right_aligned', Image, self.image_callback)
        self.pub = rospy.Publisher('/yolo/traffic_lights/image', Image, queue_size=1)

    def image_callback(self, msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:
            rospy.logerr(f"cv_bridge error: {e}")
            return

        results = self.model(cv_image, classes=[9], verbose=False)
        detections = results[0].boxes

        if detections is not None and len(detections) > 0:
            annotated = results[0].plot()

            for box in detections:
                xyxy = box.xyxy[0].cpu().numpy().astype(int)
                confidence_yolo = float(box.conf[0])  # YOLO confidence [0,1]
    
                x1, y1, x2, y2 = xyxy
                traffic_light_roi = cv_image[y1:y2, x1:x2]

                # Red detection in HSV
                hsv = cv2.cvtColor(traffic_light_roi, cv2.COLOR_BGR2HSV)
                lower_red1 = np.array([0, 70, 50])
                upper_red1 = np.array([10, 255, 255])
                lower_red2 = np.array([170, 70, 50])
                upper_red2 = np.array([180, 255, 255])

                red_mask1 = cv2.inRange(hsv, lower_red1, upper_red1)
                red_mask2 = cv2.inRange(hsv, lower_red2, upper_red2)
                red_mask = red_mask1 | red_mask2

                red_pixel_count = cv2.countNonZero(red_mask)
                total_pixels = traffic_light_roi.shape[0] * traffic_light_roi.shape[1]
                red_percentage = (red_pixel_count / total_pixels) * 100 if total_pixels > 0 else 0

                if red_pixel_count > 5:
                    red_confidence = min(100, int(red_percentage))
                    rospy.loginfo(
                        f"Traffic light status: RED | red-pixel-confidence: {red_confidence}% | YOLO-confidence: {confidence_yolo:.2%}"
                    )
                else:
                    rospy.loginfo(
                        f"Traffic light detected (YOLO-confidence: {confidence_yolo:.2%}), but RED signal not confirmed."
                    )


            img_msg = self.bridge.cv2_to_imgmsg(annotated, 'bgr8')
            self.pub.publish(img_msg)
        else:
            rospy.loginfo("No traffic lights detected.")

if __name__ == '__main__':
    rospy.init_node('yolo_traffic_node')
    YoloTrafficNode()
    rospy.spin()

#!/usr/bin/env python3
# =============================================================================
# Object Detector Node (YOLOv8)
#
# Detects specified classes in a configurable image topic and publishes
# bounding boxes. No 3D estimation; only 2D detection results.
#
# Author: Maximilian Schindler
# Date: 2025-07-10
# =============================================================================

import rospy
from sensor_msgs.msg import Image
from perception.msg import BoundingBoxes  # Custom message type
from cv_bridge import CvBridge
from ultralytics import YOLO
import numpy as np
import os
import cv2

class ObjectDetectorNode:
    def __init__(self):
        """Initialize detector, model, publishers, and subscribers."""
        rospy.loginfo("Initializing Object Detector Node...")

        # Load parameters or use defaults
        self.image_topic = rospy.get_param(
            '~image_topic',
            '/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraRight/image_raw'
        )
        self.class1 = rospy.get_param('~class1', 2)  # Default: car
        self.class2 = rospy.get_param('~class2', 9)  # Default: traffic light

        # Path to model file (default is package-relative)
        self.model_path = rospy.get_param(
            '~model_path',
            os.path.join(os.path.dirname(__file__), '../data/models/best.pt')
        )

        # Load YOLOv8 model
        self.model = YOLO(self.model_path)

        # Bridge for converting ROS <-> OpenCV images
        self.bridge = CvBridge()

        # Publisher for bounding boxes (custom message)
        self.pub_detections = rospy.Publisher(
            '/perception/object_detector/detections',
            BoundingBoxes,
            queue_size=10
        )

        # Publisher for image with drawn bounding boxes
        self.pub_bbox_image = rospy.Publisher(
            '/perception/object_detector/bbox_image',
            Image,
            queue_size=1
        )

        # Subscribe to image topic
        rospy.Subscriber(
            self.image_topic,
            Image,
            self.image_callback,
            queue_size=1
        )

    def image_callback(self, img_msg):
        """Handle incoming image, run detection, publish results."""
        try:
            cv_img = self.bridge.imgmsg_to_cv2(img_msg, 'bgr8')
        except Exception as e:
            rospy.logerr(f"cv_bridge error: {e}")
            return

        # Run YOLO model for selected class IDs
        results = self.model(
            cv_img,
            classes=[self.class1, self.class2],
            verbose=False
        )
        detections = results[0].boxes

        # Prepare detection message
        msg = BoundingBoxes()
        msg.header = img_msg.header

        # Copy image for drawing
        bbox_img = cv_img.copy()

        # If detections exist, draw and record them
        if detections is not None and len(detections) > 0:
            for box in detections:
                # Extract coordinates and metadata
                xyxy = box.xyxy[0].cpu().numpy().astype(int)
                conf = int(box.conf[0] * 1000)
                cls = int(box.cls[0])

                # Append detection data to message
                msg.data.extend([
                    xyxy[0], xyxy[1], xyxy[2],
                    xyxy[3], cls, conf
                ])

                # Color depends on class
                color = (0, 255, 0) if cls == self.class1 else (0, 0, 255)

                # Draw rectangle
                cv2.rectangle(
                    bbox_img,
                    (xyxy[0], xyxy[1]),
                    (xyxy[2], xyxy[3]),
                    color,
                    2
                )

                # Draw label with class and confidence
                label = f"{cls}:{conf/1000:.2f}"
                cv2.putText(
                    bbox_img,
                    label,
                    (xyxy[0], xyxy[1] - 10),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    color,
                    2
                )

        # Publish detection data
        self.pub_detections.publish(msg)

        # Convert and publish image with boxes
        try:
            bbox_img_msg = self.bridge.cv2_to_imgmsg(bbox_img, 'bgr8')
            bbox_img_msg.header = img_msg.header
            self.pub_bbox_image.publish(bbox_img_msg)
        except Exception as e:
            rospy.logerr(f"cv_bridge error (bbox image): {e}")

if __name__ == '__main__':
    # Initialize ROS node and start spinning
    rospy.init_node('object_detector_node')
    ObjectDetectorNode()
    rospy.spin()

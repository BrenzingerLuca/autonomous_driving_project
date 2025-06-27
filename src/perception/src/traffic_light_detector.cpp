#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <std_msgs/String.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <image_transport/image_transport.h>

ros::Publisher traffic_light_pub;

void imageCallback(const sensor_msgs::ImageConstPtr& msg)
{
    cv_bridge::CvImagePtr cv_ptr;
    try {
        // Bild in OpenCV format konvertieren
        cv_ptr = cv_bridge::toCvCopy(msg, "bgr8");
    }
    catch (cv_bridge::Exception& e) {
        ROS_ERROR("cv_bridge exception: %s", e.what());
        return;
    }

    cv::Mat img = cv_ptr->image;
    cv::Mat hsv;
    cv::cvtColor(img, hsv, cv::COLOR_BGR2HSV);

    // Rot erkennen (zwei Bereiche im HSV)
    cv::Mat mask_red1, mask_red2, mask_red;
    cv::inRange(hsv, cv::Scalar(0, 100, 100), cv::Scalar(10, 255, 255), mask_red1);
    cv::inRange(hsv, cv::Scalar(160, 100, 100), cv::Scalar(179, 255, 255), mask_red2);
    mask_red = mask_red1 | mask_red2;
    int red_pixels = cv::countNonZero(mask_red);

    // Debug: red pixel mask als Bild veröffentlichen
    static ros::Publisher debug_red_pub = ros::NodeHandle().advertise<sensor_msgs::Image>("/debug/red_pixels", 1);
    cv_bridge::CvImage debug_red_msg;
    debug_red_msg.header = msg->header;
    debug_red_msg.encoding = "mono8";
    debug_red_msg.image = mask_red;
    debug_red_pub.publish(debug_red_msg.toImageMsg());

    // Grün erkennen
    cv::Mat mask_green;
    cv::inRange(hsv, cv::Scalar(45, 100, 100), cv::Scalar(75, 255, 255), mask_green);
    int green_pixels = cv::countNonZero(mask_green);

    // Schwellenwerte für Erkennung (anpassen je nach Kamera & Licht)
    const int threshold = 50;

    std_msgs::String status_msg;
    if (red_pixels > threshold)
        status_msg.data = "RED";
    else if (green_pixels > threshold)
        status_msg.data = "GREEN";
    else
        status_msg.data = "UNKNOWN";

    traffic_light_pub.publish(status_msg);
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "traffic_light_detector");
    ros::NodeHandle nh;

    image_transport::ImageTransport it(nh);
    // Subscribe to the RGB camera instead of the semantic camera
    image_transport::Subscriber sub = it.subscribe("/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraLeft/image_raw", 1, imageCallback);
    traffic_light_pub = nh.advertise<std_msgs::String>("traffic_light_status", 10);

    ros::spin();
    return 0;
}

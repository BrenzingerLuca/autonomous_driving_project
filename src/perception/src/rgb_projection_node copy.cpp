#include <ros/ros.h>
#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/CameraInfo.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <image_geometry/pinhole_camera_model.h>
#include <opencv2/opencv.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>

class RGBProjectionNode
{
public:
    RGBProjectionNode() : 
        tf_buffer_(),
        tf_listener_(tf_buffer_),
        it_(nh_),
        depth_camera_model_initialized_(false),
        rgb_left_model_initialized_(false),
        rgb_right_model_initialized_(false)
    {
        ros::NodeHandle private_nh("~");
        
        // Load parameters
        loadParameters(private_nh);
        
        // Setup subscribers
        depth_info_sub_ = nh_.subscribe(depth_camera_info_topic_, 1, 
                                       &RGBProjectionNode::depthCameraInfoCallback, this);
        rgb_left_info_sub_ = nh_.subscribe(rgb_left_info_topic_, 1, 
                                          &RGBProjectionNode::rgbLeftInfoCallback, this);
        rgb_right_info_sub_ = nh_.subscribe(rgb_right_info_topic_, 1, 
                                           &RGBProjectionNode::rgbRightInfoCallback, this);
        
        // Setup image subscribers
        rgb_left_sub_.subscribe(nh_, rgb_left_image_topic_, 1);
        rgb_right_sub_.subscribe(nh_, rgb_right_image_topic_, 1);
        
        // Setup synchronizer for RGB images
        sync_.reset(new Sync(SyncPolicy(queue_size_), rgb_left_sub_, rgb_right_sub_));
        sync_->registerCallback(boost::bind(&RGBProjectionNode::imageCallback, this, _1, _2));
        
        // Setup publishers
        rgb_left_aligned_pub_ = it_.advertise(rgb_left_aligned_topic_, 1);
        rgb_right_aligned_pub_ = it_.advertise(rgb_right_aligned_topic_, 1);
        
        if (publish_overlay_) {
            debug_overlay_pub_ = it_.advertise(debug_overlay_topic_, 1);
        }
        
        ROS_INFO("RGB Projection Node initialized");
        ROS_INFO("Waiting for camera info messages...");
    }

private:
    // ROS components
    ros::NodeHandle nh_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    image_transport::ImageTransport it_;
    
    // Subscribers
    ros::Subscriber depth_info_sub_;
    ros::Subscriber rgb_left_info_sub_;
    ros::Subscriber rgb_right_info_sub_;
    
    message_filters::Subscriber<sensor_msgs::Image> rgb_left_sub_;
    message_filters::Subscriber<sensor_msgs::Image> rgb_right_sub_;
    
    typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::Image, sensor_msgs::Image> SyncPolicy;
    typedef message_filters::Synchronizer<SyncPolicy> Sync;
    boost::shared_ptr<Sync> sync_;
    
    // Publishers
    image_transport::Publisher rgb_left_aligned_pub_;
    image_transport::Publisher rgb_right_aligned_pub_;
    image_transport::Publisher debug_overlay_pub_;
    
    // Camera models
    image_geometry::PinholeCameraModel depth_camera_model_;
    image_geometry::PinholeCameraModel rgb_left_model_;
    image_geometry::PinholeCameraModel rgb_right_model_;
    bool depth_camera_model_initialized_;
    bool rgb_left_model_initialized_;
    bool rgb_right_model_initialized_;
    
    // Parameters
    std::string depth_camera_info_topic_;
    std::string rgb_left_image_topic_;
    std::string rgb_right_image_topic_;
    std::string rgb_left_info_topic_;
    std::string rgb_right_info_topic_;
    std::string rgb_left_aligned_topic_;
    std::string rgb_right_aligned_topic_;
    std::string debug_overlay_topic_;
    
    std::string depth_camera_frame_;
    std::string rgb_left_frame_;
    std::string rgb_right_frame_;
    
    std::string interpolation_method_;
    double publish_rate_;
    int queue_size_;
    bool publish_overlay_;
    bool log_timing_;
    bool log_transform_info_;
    
    void loadParameters(ros::NodeHandle& nh)
    {
        // Input topics
        nh.param("input_topics/depth_camera_info", depth_camera_info_topic_, 
                std::string("/Unity_ROS_message_Rx/OurCar/Sensors/DepthCamera/camera_info"));
        nh.param("input_topics/rgb_left_image", rgb_left_image_topic_, 
                std::string("/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraLeft/image_raw"));
        nh.param("input_topics/rgb_right_image", rgb_right_image_topic_, 
                std::string("/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraRight/image_raw"));
        nh.param("input_topics/rgb_left_info", rgb_left_info_topic_, 
                std::string("/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraLeft/camera_info"));
        nh.param("input_topics/rgb_right_info", rgb_right_info_topic_, 
                std::string("/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraRight/camera_info"));
        
        // Output topics
        nh.param("output_topics/rgb_left_aligned", rgb_left_aligned_topic_, 
                std::string("/perception/rgb_left_aligned"));
        nh.param("output_topics/rgb_right_aligned", rgb_right_aligned_topic_, 
                std::string("/perception/rgb_right_aligned"));
        nh.param("output_topics/debug_overlay", debug_overlay_topic_, 
                std::string("/perception/projection_debug"));
        
        // Frame names
        nh.param("frames/depth_camera", depth_camera_frame_, 
                std::string("OurCar/Sensors/DepthCamera"));
        nh.param("frames/rgb_left", rgb_left_frame_, 
                std::string("OurCar/Sensors/RGBCameraLeft"));
        nh.param("frames/rgb_right", rgb_right_frame_, 
                std::string("OurCar/Sensors/RGBCameraRight"));
        
        // Processing parameters
        nh.param("processing/interpolation_method", interpolation_method_, std::string("linear"));
        nh.param("processing/publish_rate", publish_rate_, 30.0);
        nh.param("processing/queue_size", queue_size_, 5);
        
        // Debug options
        nh.param("debug/publish_overlay", publish_overlay_, true);
        nh.param("debug/log_timing", log_timing_, true);
        nh.param("debug/log_transform_info", log_transform_info_, false);
    }
    
    void depthCameraInfoCallback(const sensor_msgs::CameraInfo::ConstPtr& msg)
    {
        if (!depth_camera_model_initialized_) {
            depth_camera_model_.fromCameraInfo(msg);
            depth_camera_model_initialized_ = true;
            ROS_INFO("Depth camera model initialized");
        }
    }
    
    void rgbLeftInfoCallback(const sensor_msgs::CameraInfo::ConstPtr& msg)
    {
        if (!rgb_left_model_initialized_) {
            rgb_left_model_.fromCameraInfo(msg);
            rgb_left_model_initialized_ = true;
            ROS_INFO("RGB left camera model initialized");
        }
    }
    
    void rgbRightInfoCallback(const sensor_msgs::CameraInfo::ConstPtr& msg)
    {
        if (!rgb_right_model_initialized_) {
            rgb_right_model_.fromCameraInfo(msg);
            rgb_right_model_initialized_ = true;
            ROS_INFO("RGB right camera model initialized");
        }
    }
    
    void imageCallback(const sensor_msgs::Image::ConstPtr& rgb_left_msg,
                      const sensor_msgs::Image::ConstPtr& rgb_right_msg)
    {
        if (!depth_camera_model_initialized_ || !rgb_left_model_initialized_ || !rgb_right_model_initialized_) {
            ROS_WARN_THROTTLE(5.0, "Camera models not initialized yet, skipping image processing");
            return;
        }
        
        auto start_time = ros::Time::now();
        
        try {
            // Convert ROS images to OpenCV
            cv_bridge::CvImagePtr rgb_left_cv = cv_bridge::toCvCopy(rgb_left_msg, sensor_msgs::image_encodings::BGR8);
            cv_bridge::CvImagePtr rgb_right_cv = cv_bridge::toCvCopy(rgb_right_msg, sensor_msgs::image_encodings::BGR8);
            
            // Get transforms
            geometry_msgs::TransformStamped left_to_depth, right_to_depth;
            try {
                left_to_depth = tf_buffer_.lookupTransform(depth_camera_frame_, rgb_left_frame_, 
                                                          rgb_left_msg->header.stamp, ros::Duration(0.1));
                right_to_depth = tf_buffer_.lookupTransform(depth_camera_frame_, rgb_right_frame_, 
                                                           rgb_right_msg->header.stamp, ros::Duration(0.1));
            } catch (tf2::TransformException& ex) {
                ROS_WARN_THROTTLE(1.0, "Failed to get transforms: %s", ex.what());
                return;
            }
            
            // =============================================================
            // ==== UNBEDINGTE AUSGABE (max. alle 5 Sekunden) ===============
            // =============================================================
            
            // WICHTIG: Die Frame-IDs, die hier ausgegeben werden, können abweichen von denen in lookupTransform,
            // je nachdem, wie TF die Kette auflöst. left_to_depth.header.frame_id ist das Ziel,
            // left_to_depth.child_frame_id ist die Quelle. Das lookupTransform fragt aber 
            // Target, Source an. Das ist normal und wird intern korrekt gehandhabt.
            
            ROS_INFO_STREAM("--- Left Cam (" << rgb_left_frame_ << ") ---");
            ROS_INFO_STREAM("  Translation [x, y, z]: [" 
                                   << left_to_depth.transform.translation.x << ", " 
                                   << left_to_depth.transform.translation.y << ", " 
                                   << left_to_depth.transform.translation.z << "]");
            tf2::Quaternion q_left;
            tf2::fromMsg(left_to_depth.transform.rotation, q_left);
            double r_l, p_l, y_l;
            tf2::Matrix3x3(q_left).getRPY(r_l, p_l, y_l);
            ROS_INFO_STREAM("  Rotation (RPY in Deg): [" << r_l * 180.0/M_PI << ", " << p_l * 180.0/M_PI << ", " << y_l * 180.0/M_PI << "]");
            
            // --- Details für die rechte Kamera ---
            ROS_INFO_STREAM("--- Right Cam (" << rgb_right_frame_ << ") ---");
            ROS_INFO_STREAM("  Translation [x, y, z]: [" 
                                   << right_to_depth.transform.translation.x << ", " 
                                   << right_to_depth.transform.translation.y << ", " 
                                   << right_to_depth.transform.translation.z << "]");
            tf2::Quaternion q_right;
            tf2::fromMsg(right_to_depth.transform.rotation, q_right);
            double r_r, p_r, y_r;
            tf2::Matrix3x3(q_right).getRPY(r_r, p_r, y_r);
            ROS_INFO_STREAM("  Rotation (RPY in Deg): [" << r_r * 180.0/M_PI << ", " << p_r * 180.0/M_PI << ", " << y_r * 180.0/M_PI << "]");
            ROS_INFO_STREAM_THROTTLE(5.0, "--------------------------------------------------------");


            // Hole das aktuelle Depth-Bild (float32, Meter) aus dem ROS-Topic
            // Annahme: Das Depth-Bild ist bereits im depth_camera_frame_ und synchronisiert
            // Hole das aktuellste Depth-Bild aus dem ROS-Buffer (hier als Beispiel)
            sensor_msgs::ImageConstPtr depth_msg = ros::topic::waitForMessage<sensor_msgs::Image>("/perception/depth_image_float", nh_, ros::Duration(0.1));
            if (!depth_msg) {
                ROS_WARN_THROTTLE(1.0, "Kein aktuelles Depth-Bild erhalten, überspringe Projektion!");
                return;
            }
            cv_bridge::CvImagePtr depth_cv = cv_bridge::toCvCopy(depth_msg, sensor_msgs::image_encodings::TYPE_32FC1);
            cv::Mat depth_map = depth_cv->image;

            // Project RGB images to depth camera frame (mit echtem Depth-Map!)
            cv::Mat left_aligned = projectImage(rgb_left_cv->image, rgb_left_model_, 
                                               depth_camera_model_, left_to_depth, depth_map);
            cv::Mat right_aligned = projectImage(rgb_right_cv->image, rgb_right_model_, 
                                                depth_camera_model_, right_to_depth, depth_map);
            
            // Publish aligned images
            publishAlignedImage(left_aligned, rgb_left_aligned_pub_, rgb_left_msg->header, "left");
            publishAlignedImage(right_aligned, rgb_right_aligned_pub_, rgb_right_msg->header, "right");
            
            // Publish debug overlay if enabled
            if (publish_overlay_ && debug_overlay_pub_.getNumSubscribers() > 0) {
                cv::Mat debug_overlay = createDebugOverlay(rgb_left_cv->image, left_aligned, 
                                                         rgb_right_cv->image, right_aligned);
                publishDebugOverlay(debug_overlay, rgb_left_msg->header);
            }
            
            if (log_timing_) {
                auto end_time = ros::Time::now();
                ROS_INFO_THROTTLE(5.0, "Projection processing time: %.2f ms", 
                                 (end_time - start_time).toSec() * 1000.0);
            }
            
        } catch (const std::exception& e) {
            ROS_ERROR("Error processing images: %s", e.what());
        }
    }
    
cv::Mat projectImage(const cv::Mat& src_image, 
                    const image_geometry::PinholeCameraModel& src_model,
                    const image_geometry::PinholeCameraModel& dst_model,
                    const geometry_msgs::TransformStamped& transform,
                    const cv::Mat& depth_map)
{
    cv::Mat dst_image = cv::Mat::zeros(dst_model.fullResolution().height, 
                                      dst_model.fullResolution().width, src_image.type());
    
    // Convert transform to OpenCV format
    tf2::Transform tf_transform;
    tf2::fromMsg(transform.transform, tf_transform);
    
    // Für jeden Pixel im Zielbild: echten Tiefenwert verwenden!
    for (int v = 0; v < dst_image.rows; v++) {
        for (int u = 0; u < dst_image.cols; u++) {
            float depth = depth_map.at<float>(v, u);
            if (std::isnan(depth) || depth <= 0.1) continue; // Filtere ungültige Werte

            // 3D-Punkt im Ziel-Kamerasystem (Depth-Kamera)
            cv::Point3d dst_ray = dst_model.projectPixelTo3dRay(cv::Point2d(u, v));
            cv::Point3d dst_point_3d = dst_ray * depth;

            // In Quellkamera transformieren
            tf2::Vector3 dst_point(dst_point_3d.x, dst_point_3d.y, dst_point_3d.z);
            tf2::Vector3 src_point = tf_transform.inverse() * dst_point;

            // Auf Quellbild zurückprojizieren
            cv::Point3d src_point_cv(src_point.x(), src_point.y(), src_point.z());
            cv::Point2d src_pixel = src_model.project3dToPixel(src_point_cv);

            if (src_pixel.x >= 0 && src_pixel.x < src_image.cols &&
                src_pixel.y >= 0 && src_pixel.y < src_image.rows) {
                // Interpolate pixel value
                cv::Vec3b pixel_value;
                if (interpolation_method_ == "nearest") {
                    int src_u = cvRound(src_pixel.x);
                    int src_v = cvRound(src_pixel.y);
                    pixel_value = src_image.at<cv::Vec3b>(src_v, src_u);
                } else {
                    // Bilinear interpolation
                    pixel_value = bilinearInterpolate(src_image, src_pixel.x, src_pixel.y);
                }
                dst_image.at<cv::Vec3b>(v, u) = pixel_value;
            }
        }
    }
    return dst_image;
}
    
    cv::Vec3b bilinearInterpolate(const cv::Mat& image, double x, double y)
    {
        int x1 = static_cast<int>(std::floor(x));
        int y1 = static_cast<int>(std::floor(y));
        int x2 = x1 + 1;
        int y2 = y1 + 1;
        
        // Clamp to image bounds
        x1 = std::max(0, std::min(x1, image.cols - 1));
        y1 = std::max(0, std::min(y1, image.rows - 1));
        x2 = std::max(0, std::min(x2, image.cols - 1));
        y2 = std::max(0, std::min(y2, image.rows - 1));
        
        double dx = x - x1;
        double dy = y - y1;
        
        cv::Vec3b p1 = image.at<cv::Vec3b>(y1, x1);
        cv::Vec3b p2 = image.at<cv::Vec3b>(y1, x2);
        cv::Vec3b p3 = image.at<cv::Vec3b>(y2, x1);
        cv::Vec3b p4 = image.at<cv::Vec3b>(y2, x2);
        
        cv::Vec3b result;
        for (int c = 0; c < 3; c++) {
            double val = (1 - dx) * (1 - dy) * p1[c] +
                        dx * (1 - dy) * p2[c] +
                        (1 - dx) * dy * p3[c] +
                        dx * dy * p4[c];
            result[c] = static_cast<uchar>(std::round(val));
        }
        
        return result;
    }
    
    void publishAlignedImage(const cv::Mat& image, image_transport::Publisher& pub, 
                           const std_msgs::Header& header, const std::string& side)
    {
        if (pub.getNumSubscribers() > 0) {
            cv_bridge::CvImage cv_image;
            cv_image.header = header;
            cv_image.header.frame_id = depth_camera_frame_;
            cv_image.encoding = sensor_msgs::image_encodings::BGR8;
            cv_image.image = image;
            
            pub.publish(cv_image.toImageMsg());
            ROS_INFO_THROTTLE(5.0, "Published %s aligned image", side.c_str());
        }
    }
    
    cv::Mat createDebugOverlay(const cv::Mat& left_orig, const cv::Mat& left_aligned,
                              const cv::Mat& right_orig, const cv::Mat& right_aligned)
    {
        // Create a 2x2 grid showing original and aligned images
        int height = std::max(left_orig.rows, left_aligned.rows);
        int width = std::max(left_orig.cols, left_aligned.cols);
        
        cv::Mat overlay(height * 2, width * 2, CV_8UC3, cv::Scalar(0, 0, 0));
        
        // Resize images to fit in grid
        cv::Mat left_orig_resized, left_aligned_resized, right_orig_resized, right_aligned_resized;
        cv::resize(left_orig, left_orig_resized, cv::Size(width, height));
        cv::resize(left_aligned, left_aligned_resized, cv::Size(width, height));
        cv::resize(right_orig, right_orig_resized, cv::Size(width, height));
        cv::resize(right_aligned, right_aligned_resized, cv::Size(width, height));
        
        // Copy images to overlay
        left_orig_resized.copyTo(overlay(cv::Rect(0, 0, width, height)));
        left_aligned_resized.copyTo(overlay(cv::Rect(width, 0, width, height)));
        right_orig_resized.copyTo(overlay(cv::Rect(0, height, width, height)));
        right_aligned_resized.copyTo(overlay(cv::Rect(width, height, width, height)));
        
        // Add labels
        cv::putText(overlay, "Left Original", cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(0, 255, 0), 2);
        cv::putText(overlay, "Left Aligned", cv::Point(width + 10, 30), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(0, 255, 0), 2);
        cv::putText(overlay, "Right Original", cv::Point(10, height + 30), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(0, 255, 0), 2);
        cv::putText(overlay, "Right Aligned", cv::Point(width + 10, height + 30), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(0, 255, 0), 2);
        
        return overlay;
    }
    
    void publishDebugOverlay(const cv::Mat& overlay, const std_msgs::Header& header)
    {
        cv_bridge::CvImage cv_image;
        cv_image.header = header;
        cv_image.header.frame_id = depth_camera_frame_;
        cv_image.encoding = sensor_msgs::image_encodings::BGR8;
        cv_image.image = overlay;
        
        debug_overlay_pub_.publish(cv_image.toImageMsg());
    }
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "rgb_projection_node");
    
    RGBProjectionNode node;
    
    ros::spin();
    return 0;
}

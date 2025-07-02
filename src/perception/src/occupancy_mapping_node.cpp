#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/OccupancyGrid.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <octomap_msgs/Octomap.h>
#include <octomap_msgs/conversions.h>
#include <octomap/octomap.h>
#include <octomap/OcTree.h>
#include <image_geometry/pinhole_camera_model.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl_ros/point_cloud.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include "perception/Obstacle.h"
#include "perception/ObstacleArray.h"

class OccupancyMappingNode
{
public:
    OccupancyMappingNode() : 
        tf_buffer_(),
        tf_listener_(tf_buffer_),
        octomap_(nullptr),
        camera_model_(),
        camera_model_initialized_(false),
        camera_info_received_(false)
    {
        ros::NodeHandle nh;
        ros::NodeHandle private_nh("~");
        
        // Load parameters
        loadParameters(private_nh);
        
        // Initialize OctoMap
        octomap_.reset(new octomap::OcTree(octomap_resolution_));
        
        // Subscribers
        depth_sub_ = nh.subscribe("/Unity_ROS_message_Rx/OurCar/Sensors/DepthCamera/image_raw", 
                                 1, &OccupancyMappingNode::depthCallback, this);
        camera_info_sub_ = nh.subscribe("/Unity_ROS_message_Rx/OurCar/Sensors/DepthCamera/camera_info", 
                                       1, &OccupancyMappingNode::cameraInfoCallback, this);
        
        // Publishers
        occupancy_grid_pub_ = nh.advertise<nav_msgs::OccupancyGrid>("/perception/occupancy_grid", 1);
        obstacles_pub_ = nh.advertise<perception::ObstacleArray>("/perception/obstacles", 1);
        octomap_pub_ = nh.advertise<octomap_msgs::Octomap>("/perception/octomap", 1);
        pointcloud_pub_ = nh.advertise<sensor_msgs::PointCloud2>("/perception/depth_pointcloud", 1);
        
        // Timers
        static_map_timer_ = nh.createTimer(ros::Duration(1.0 / update_rate_static_), 
                                          &OccupancyMappingNode::publishStaticMap, this);
        dynamic_obstacles_timer_ = nh.createTimer(ros::Duration(1.0 / update_rate_dynamic_), 
                                                 &OccupancyMappingNode::publishDynamicObstacles, this);
        
        ROS_INFO("Occupancy Mapping Node initialized");
        ROS_INFO("Mapping range: %.1fm, Cell resolution: %.2fm, Vehicle height: %.2fm", 
                 mapping_range_, cell_resolution_, vehicle_height_);
    }

private:
    // ROS components
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    
    // Subscribers and Publishers
    ros::Subscriber depth_sub_;
    ros::Subscriber camera_info_sub_;
    ros::Publisher occupancy_grid_pub_;
    ros::Publisher obstacles_pub_;
    ros::Publisher octomap_pub_;
    ros::Publisher pointcloud_pub_;
    
    // Timers
    ros::Timer static_map_timer_;
    ros::Timer dynamic_obstacles_timer_;
    
    // Camera model
    image_geometry::PinholeCameraModel camera_model_;
    bool camera_model_initialized_;
    bool camera_info_received_;
    
    // Frame names
    std::string world_frame_;
    std::string camera_frame_;
    
    // Sensor parameters
    double sensor_max_range_;
    
    // OctoMap
    std::shared_ptr<octomap::OcTree> octomap_;
    
    // Parameters
    double mapping_range_;
    double cell_resolution_;
    double vehicle_height_;
    double update_rate_static_;
    double update_rate_dynamic_;
    double min_obstacle_size_;
    double max_obstacle_velocity_;
    double octomap_resolution_;
    double occupancy_threshold_;
    double free_threshold_;
    double max_depth_range_;
    double min_depth_range_;
    
    // Obstacle tracking
    std::vector<perception::Obstacle> previous_obstacles_;
    ros::Time last_obstacle_update_;
    
    void loadParameters(ros::NodeHandle& nh)
    {
        nh.param("mapping_range", mapping_range_, 100.0);
        nh.param("cell_resolution", cell_resolution_, 0.2);
        nh.param("vehicle_height", vehicle_height_, 1.27);
        nh.param("update_rate_static", update_rate_static_, 5.0);
        nh.param("update_rate_dynamic", update_rate_dynamic_, 15.0);
        nh.param("min_obstacle_size", min_obstacle_size_, 0.5);
        nh.param("max_obstacle_velocity", max_obstacle_velocity_, 20.0);
        nh.param("octomap_resolution", octomap_resolution_, 0.1);
        nh.param("occupancy_threshold", occupancy_threshold_, 0.65);
        nh.param("free_threshold", free_threshold_, 0.12);
        nh.param("max_depth_range", max_depth_range_, 50.0);
        nh.param("min_depth_range", min_depth_range_, 0.5);
        nh.param("world_frame", world_frame_, std::string("world"));
        nh.param("camera_frame", camera_frame_, std::string("OurCar/Sensors/DepthCamera"));
        nh.param("sensor_max_range", sensor_max_range_, 50.0);
    }
    
    void cameraInfoCallback(const sensor_msgs::CameraInfo::ConstPtr& msg)
    {
        if (!camera_model_initialized_)
        {
            camera_model_.fromCameraInfo(msg);
            camera_model_initialized_ = true;
            camera_info_received_ = true;
            ROS_INFO("Camera model initialized");
        }
    }
    
    void depthCallback(const sensor_msgs::Image::ConstPtr& depth_msg)
    {
        if (!camera_info_received_) {
            ROS_WARN_THROTTLE(5.0, "Camera info not received yet, skipping depth image");
            return;
        }

        try {
            // Convert ROS depth image to OpenCV
            cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(depth_msg, sensor_msgs::image_encodings::TYPE_32FC1);
            cv::Mat depth_image = cv_ptr->image;

            ROS_INFO_THROTTLE(5.0, "Processing depth image %dx%d", depth_image.cols, depth_image.rows);

            // Get transform from camera to world
            geometry_msgs::TransformStamped transform_stamped;
            try {
                transform_stamped = tf_buffer_.lookupTransform(world_frame_, camera_frame_, 
                                                             depth_msg->header.stamp, ros::Duration(0.1));
            } catch (tf2::TransformException& ex) {
                ROS_WARN("Failed to get transform from %s to %s: %s", 
                         camera_frame_.c_str(), world_frame_.c_str(), ex.what());
                return;
            }

            // Create point cloud for visualization
            pcl::PointCloud<pcl::PointXYZ> cloud;
            cloud.header.frame_id = world_frame_;
            cloud.header.stamp = pcl_conversions::toPCL(depth_msg->header.stamp);

            // Convert depth image to 3D points
            octomap::Pointcloud octo_cloud;
            int valid_points = 0;
            
            for (int v = 0; v < depth_image.rows; v++) {
                for (int u = 0; u < depth_image.cols; u++) {
                    float depth = depth_image.at<float>(v, u);
                    
                    // Skip invalid depth values
                    if (std::isnan(depth) || std::isinf(depth) || depth <= 0.0 || depth > sensor_max_range_) {
                        continue;
                    }

                    // Project pixel to 3D point in camera frame
                    cv::Point3d ray = camera_model_.projectPixelTo3dRay(cv::Point2d(u, v));
                    cv::Point3d point_camera(ray.x * depth, ray.y * depth, ray.z * depth);

                    // Transform to world frame
                    geometry_msgs::PointStamped point_camera_msg;
                    point_camera_msg.header.frame_id = camera_frame_;
                    point_camera_msg.header.stamp = depth_msg->header.stamp;
                    point_camera_msg.point.x = point_camera.x;
                    point_camera_msg.point.y = point_camera.y;
                    point_camera_msg.point.z = point_camera.z;

                    geometry_msgs::PointStamped point_world_msg;
                    tf2::doTransform(point_camera_msg, point_world_msg, transform_stamped);

                    // Add to octomap
                    octo_cloud.push_back(point_world_msg.point.x, 
                                       point_world_msg.point.y, 
                                       point_world_msg.point.z);

                    // Add to PCL cloud for visualization
                    pcl::PointXYZ pcl_point;
                    pcl_point.x = point_world_msg.point.x;
                    pcl_point.y = point_world_msg.point.y;
                    pcl_point.z = point_world_msg.point.z;
                    cloud.points.push_back(pcl_point);

                    valid_points++;
                }
            }

            ROS_INFO_THROTTLE(5.0, "Generated %d valid points from depth image", valid_points);

            // Publish point cloud for visualization
            if (pointcloud_pub_.getNumSubscribers() > 0 && !cloud.points.empty()) {
                sensor_msgs::PointCloud2 cloud_msg;
                pcl::toROSMsg(cloud, cloud_msg);
                cloud_msg.header.frame_id = world_frame_;
                cloud_msg.header.stamp = depth_msg->header.stamp;
                pointcloud_pub_.publish(cloud_msg);
                ROS_INFO_THROTTLE(5.0, "Published point cloud with %lu points", cloud.points.size());
            }

            if (valid_points > 0) {
                // Insert points into octomap
                octomap::point3d sensor_origin(
                    transform_stamped.transform.translation.x,
                    transform_stamped.transform.translation.y,
                    transform_stamped.transform.translation.z);

                octomap_->insertPointCloud(octo_cloud, sensor_origin);
                ROS_INFO_THROTTLE(5.0, "Inserted %d points into octomap from sensor at (%.2f, %.2f, %.2f)", 
                                 valid_points, sensor_origin.x(), sensor_origin.y(), sensor_origin.z());

                // Generate and publish occupancy grid
                publishOccupancyGrid(depth_msg->header.stamp);

                // Publish empty obstacle array for now
                publishObstacleArray(depth_msg->header.stamp);
            } else {
                ROS_WARN_THROTTLE(5.0, "No valid points found in depth image");
            }

        } catch (const std::exception& e) {
            ROS_ERROR("Error processing depth image: %s", e.what());
        }
    }
    
    void processDepthImage(const cv::Mat& depth_image, const std_msgs::Header& header)
    {
        ROS_INFO_THROTTLE(2.0, "Processing depth image from frame: %s", header.frame_id.c_str());
        
        // Get transform from camera to world
        geometry_msgs::TransformStamped camera_to_world;
        try
        {
            camera_to_world = tf_buffer_.lookupTransform("world", header.frame_id, 
                                                        header.stamp, ros::Duration(0.1));
            ROS_INFO_THROTTLE(5.0, "Successfully got transform from %s to world", header.frame_id.c_str());
        }
        catch (tf2::TransformException& ex)
        {
            ROS_WARN_THROTTLE(1.0, "Could not transform from %s to world: %s", 
                             header.frame_id.c_str(), ex.what());
            return;
        }
        
        // Convert depth image to point cloud and insert into OctoMap
        insertDepthIntoOctoMap(depth_image, camera_to_world);
    }
    
    void insertDepthIntoOctoMap(const cv::Mat& depth_image, 
                               const geometry_msgs::TransformStamped& camera_to_world)
    {
        const int height = depth_image.rows;
        const int width = depth_image.cols;
        const int step = 2; // Skip pixels for performance
        
        // Extract translation and rotation
        tf2::Transform transform;
        tf2::fromMsg(camera_to_world.transform, transform);
        
        for (int v = 0; v < height; v += step)
        {
            for (int u = 0; u < width; u += step)
            {
                // Get depth value (in millimeters from Unity)
                uint16_t depth_mm = depth_image.at<uint16_t>(v, u);
                if (depth_mm == 0) continue;
                
                double depth_m = depth_mm / 1000.0; // Convert to meters
                
                // Filter depth range
                if (depth_m < min_depth_range_ || depth_m > max_depth_range_) continue;
                
                // Convert pixel to 3D point in camera frame
                cv::Point3d camera_point = camera_model_.projectPixelTo3dRay(cv::Point2d(u, v));
                camera_point.x *= depth_m;
                camera_point.y *= depth_m;
                camera_point.z = depth_m;
                
                // Transform to world coordinates
                tf2::Vector3 camera_point_tf2(camera_point.x, camera_point.y, camera_point.z);
                tf2::Vector3 world_point = transform * camera_point_tf2;
                
                // Insert occupied point into OctoMap
                octomap::point3d octomap_point(world_point.x(), world_point.y(), world_point.z());
                octomap_->updateNode(octomap_point, true); // occupied
            }
        }
        
        // Insert camera origin as free space
        tf2::Vector3 camera_origin_tf2(0, 0, 0);
        tf2::Vector3 world_origin = transform * camera_origin_tf2;
        octomap::point3d camera_origin(world_origin.x(), world_origin.y(), world_origin.z());
        
        // Cast rays from camera to occupied points for free space
        for (int v = 0; v < height; v += step * 2) // Less dense for free space
        {
            for (int u = 0; u < width; u += step * 2)
            {
                uint16_t depth_mm = depth_image.at<uint16_t>(v, u);
                if (depth_mm == 0) continue;
                
                double depth_m = depth_mm / 1000.0;
                if (depth_m < min_depth_range_ || depth_m > max_depth_range_) continue;
                
                cv::Point3d camera_point = camera_model_.projectPixelTo3dRay(cv::Point2d(u, v));
                camera_point.x *= depth_m;
                camera_point.y *= depth_m;
                camera_point.z = depth_m;
                
                tf2::Vector3 camera_point_tf2(camera_point.x, camera_point.y, camera_point.z);
                tf2::Vector3 world_point = transform * camera_point_tf2;
                
                octomap::point3d end_point(world_point.x(), world_point.y(), world_point.z());
                octomap_->insertRay(camera_origin, end_point);
            }
        }
        
        // Publish point cloud for RViz visualization
        publishPointCloud(depth_image, camera_to_world);
    }
    
    void publishPointCloud(const cv::Mat& depth_image, 
                         const geometry_msgs::TransformStamped& camera_to_world)
    {
        sensor_msgs::PointCloud2 cloud_msg;
        cloud_msg.header.stamp = ros::Time::now();
        cloud_msg.header.frame_id = "world";
        
        const int height = depth_image.rows;
        const int width = depth_image.cols;
        const int step = 2; // Skip pixels for performance
        
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
        cloud->header.frame_id = "world";
        cloud->height = 1; // Unorganized point cloud
        cloud->width = (width / step) * (height / step);
        cloud->is_dense = false;
        cloud->points.resize(cloud->width * cloud->height);
        
        size_t point_index = 0;
        for (int v = 0; v < height; v += step)
        {
            for (int u = 0; u < width; u += step)
            {
                // Get depth value (in millimeters from Unity)
                uint16_t depth_mm = depth_image.at<uint16_t>(v, u);
                if (depth_mm == 0) continue;
                
                double depth_m = depth_mm / 1000.0; // Convert to meters
                
                // Filter depth range
                if (depth_m < min_depth_range_ || depth_m > max_depth_range_) continue;
                
                // Convert pixel to 3D point in camera frame
                cv::Point3d camera_point = camera_model_.projectPixelTo3dRay(cv::Point2d(u, v));
                camera_point.x *= depth_m;
                camera_point.y *= depth_m;
                camera_point.z = depth_m;
                
                // Transform to world coordinates
                tf2::Transform transform;
                tf2::fromMsg(camera_to_world.transform, transform);
                tf2::Vector3 camera_point_tf2(camera_point.x, camera_point.y, camera_point.z);
                tf2::Vector3 world_point = transform * camera_point_tf2;
                
                pcl::PointXYZ& pcl_point = cloud->points[point_index++];
                pcl_point.x = world_point.x();
                pcl_point.y = world_point.y();
                pcl_point.z = world_point.z();
            }
        }
        
        // Convert to ROS message
        pcl::toROSMsg(*cloud, cloud_msg);
        
        // Publish point cloud
        pointcloud_pub_.publish(cloud_msg);
    }
    
    void publishOccupancyGrid(const ros::Time& stamp)
    {
        if (!octomap_) return;
        
        nav_msgs::OccupancyGrid grid;
        extract2DGrid(grid);
        grid.header.stamp = stamp;
        
        if (grid.data.size() > 0)
        {
            occupancy_grid_pub_.publish(grid);
        }
    }
    
    void publishObstacleArray(const ros::Time& stamp)
    {
        // For now, publish empty obstacle array
        // Dynamic obstacle detection would be implemented here
        perception::ObstacleArray obstacles_msg;
        obstacles_msg.header.stamp = stamp;
        obstacles_msg.header.frame_id = world_frame_;
        
        obstacles_pub_.publish(obstacles_msg);
    }

    void publishStaticMap(const ros::TimerEvent&)
    {
        if (!octomap_) return;
        
        // Create 2D occupancy grid from OctoMap
        nav_msgs::OccupancyGrid grid;
        extract2DGrid(grid);
        
        if (grid.data.size() > 0)
        {
            occupancy_grid_pub_.publish(grid);
        }
        
        // Publish full OctoMap
        octomap_msgs::Octomap octomap_msg;
        octomap_msg.header.stamp = ros::Time::now();
        octomap_msg.header.frame_id = "world";
        
        if (octomap_msgs::fullMapToMsg(*octomap_, octomap_msg))
        {
            octomap_pub_.publish(octomap_msg);
        }
    }
    
    void extract2DGrid(nav_msgs::OccupancyGrid& grid)
    {
        // Set up grid parameters
        grid.header.stamp = ros::Time::now();
        grid.header.frame_id = "world";
        
        grid.info.resolution = cell_resolution_;
        grid.info.width = static_cast<int>(2 * mapping_range_ / cell_resolution_);
        grid.info.height = static_cast<int>(2 * mapping_range_ / cell_resolution_);
        
        // Center the grid around the origin
        grid.info.origin.position.x = -mapping_range_;
        grid.info.origin.position.y = -mapping_range_;
        grid.info.origin.position.z = 0.0;
        grid.info.origin.orientation.w = 1.0;
        
        // Initialize grid data
        grid.data.resize(grid.info.width * grid.info.height, -1); // Unknown
        
        // Extract 2D slice at vehicle height
        double z_min = vehicle_height_ - 0.1; // 10cm below vehicle height
        double z_max = vehicle_height_ + 0.5; // 50cm above vehicle height
        
        for (int i = 0; i < grid.info.width; ++i)
        {
            for (int j = 0; j < grid.info.height; ++j)
            {
                double x = grid.info.origin.position.x + (i + 0.5) * grid.info.resolution;
                double y = grid.info.origin.position.y + (j + 0.5) * grid.info.resolution;
                
                bool occupied = false;
                bool observed = false;
                
                // Check all voxels in the height range
                for (double z = z_min; z <= z_max; z += octomap_resolution_)
                {
                    octomap::OcTreeNode* node = octomap_->search(x, y, z);
                    if (node)
                    {
                        observed = true;
                        if (octomap_->isNodeOccupied(node))
                        {
                            occupied = true;
                            break;
                        }
                    }
                }
                
                int index = j * grid.info.width + i;
                if (occupied)
                {
                    grid.data[index] = 100; // Occupied
                }
                else if (observed)
                {
                    grid.data[index] = 0; // Free
                }
                // else remains -1 (unknown)
            }
        }
    }
    
    void publishDynamicObstacles(const ros::TimerEvent&)
    {
        // For now, publish empty obstacle array
        // Dynamic obstacle detection would be implemented here
        perception::ObstacleArray obstacles_msg;
        obstacles_msg.header.stamp = ros::Time::now();
        obstacles_msg.header.frame_id = "world";
        
        obstacles_pub_.publish(obstacles_msg);
    }
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "occupancy_mapping_node");
    
    OccupancyMappingNode node;
    
    ros::spin();
    return 0;
}

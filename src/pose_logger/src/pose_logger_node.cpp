#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <fstream>
#include <iomanip>
#include <sstream>

class PoseDataLogger
{
private:
    ros::NodeHandle nh_;
    ros::Subscriber pose_sub_;
    std::ofstream log_file_;
    std::string pose_topic_;
    
public:
    PoseDataLogger()
    {
        // Get parameters
        nh_.param<std::string>("pose_topic", pose_topic_, "/Unity_POS_message_rx/OurCar/CoM/pose");
        
        // Create log file with timestamp
        std::stringstream ss;
        auto t = std::time(nullptr);
        auto tm = *std::localtime(&t);
        ss << "pose_log_" << std::put_time(&tm, "%Y%m%d_%H%M%S") << ".csv";
        
        log_file_.open(ss.str());
        if (!log_file_.is_open())
        {
            ROS_ERROR("Failed to open log file: %s", ss.str().c_str());
            return;
        }
        
        // Write CSV header
        log_file_ << "timestamp,x,y,z,qx,qy,qz,qw" << std::endl;
        
        ROS_INFO("Pose Data Logger initialized. Logging topic: %s", pose_topic_.c_str());
        ROS_INFO("Log file: %s", ss.str().c_str());
        
        // Subscribe to pose topic
        pose_sub_ = nh_.subscribe(pose_topic_, 10, &PoseDataLogger::poseCallback, this);
    }
    
    ~PoseDataLogger()
    {
        if (log_file_.is_open())
        {
            log_file_.close();
        }
    }
    
    void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg)
    {
        // Log the pose data
        log_file_ << std::fixed << std::setprecision(6)
                 << msg->header.stamp.toSec() << ","
                 << msg->pose.position.x << ","
                 << msg->pose.position.y << ","
                 << msg->pose.position.z << ","
                 << msg->pose.orientation.x << ","
                 << msg->pose.orientation.y << ","
                 << msg->pose.orientation.z << ","
                 << msg->pose.orientation.w << std::endl;
                 
        log_file_.flush(); // Ensure data is written immediately
    }
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "pose_data_logger");
    
    PoseDataLogger logger;
    
    ros::spin();
    
    return 0;
}
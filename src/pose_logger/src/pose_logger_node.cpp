#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <sys/stat.h>
#include <ros/package.h>
#include <unistd.h>
#include <cmath>

class PoseDataLogger
{
private:
    ros::NodeHandle nh_;
    ros::Subscriber pose_sub_;
    std::ofstream log_file_;
    std::string pose_topic_;
    double min_distance_;
    bool has_previous_pose_;
    double last_x_, last_y_;
    
public:
    PoseDataLogger()
    {
        // Get parameters
        nh_.param<std::string>("pose_topic", pose_topic_, "/Unity_ROS_message_Rx/OurCar/CoM/pose");
        nh_.param<double>("min_distance", min_distance_, 0.1);
        
        // Initialize pose tracking
        has_previous_pose_ = false;
        last_x_ = 0.0;
        last_y_ = 0.0;
        
        // Find the repository root using ROS package path
        std::string repo_root;
        try {
            std::string package_path = ros::package::getPath("pose_logger");
            // Navigate up from src/pose_logger to the workspace root
            // package_path is like: /path/to/workspace/src/pose_logger
            size_t src_pos = package_path.find("/src/");
            if (src_pos != std::string::npos) {
                repo_root = package_path.substr(0, src_pos);
            } else {
                ROS_WARN("Could not determine workspace root from package path. Using fallback method.");
                // Fallback: use current directory and search upward
                char* cwd = getcwd(NULL, 0);
                std::string current_dir(cwd);
                free(cwd);
                
                std::string search_dir = current_dir;
                while (search_dir != "/" && search_dir.length() > 1) {
                    std::string setup_file = search_dir + "/devel/setup.bash";
                    std::ifstream file(setup_file);
                    if (file.good()) {
                        repo_root = search_dir;
                        break;
                    }
                    size_t last_slash = search_dir.find_last_of('/');
                    if (last_slash != std::string::npos) {
                        search_dir = search_dir.substr(0, last_slash);
                    } else {
                        break;
                    }
                }
                
                if (repo_root.empty()) {
                    repo_root = current_dir;
                }
            }
        } catch (const std::exception& e) {
            ROS_ERROR("Error finding package path: %s. Using current directory.", e.what());
            char* cwd = getcwd(NULL, 0);
            repo_root = std::string(cwd);
            free(cwd);
        }
        
        // Create log directory
        std::string log_dir = repo_root + "/car_logs/pose";
        std::string mkdir_cmd = "mkdir -p " + log_dir;
        system(mkdir_cmd.c_str());
        
        // Create log file with timestamp
        std::stringstream ss;
        auto t = std::time(nullptr);
        auto tm = *std::localtime(&t);
        ss << log_dir << "/pose_log_" << std::put_time(&tm, "%Y%m%d_%H%M%S") << ".csv";
        
        log_file_.open(ss.str());
        if (!log_file_.is_open())
        {
            ROS_ERROR("Failed to open log file: %s", ss.str().c_str());
            return;
        }
        
        // Write CSV header
        log_file_ << "timestamp,x,y,z,qx,qy,qz,qw" << std::endl;
        
        ROS_INFO("Pose Data Logger initialized. Logging topic: %s", pose_topic_.c_str());
        ROS_INFO("Minimum distance threshold: %.2f units", min_distance_);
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
        double current_x = msg->pose.position.x;
        double current_y = msg->pose.position.y;
        
        // Check if this is the first pose or if the distance threshold is met
        bool should_log = false;
        
        if (!has_previous_pose_)
        {
            // Always log the first pose
            should_log = true;
            has_previous_pose_ = true;
        }
        else
        {
            // Calculate 2D distance from the last logged pose
            double dx = current_x - last_x_;
            double dy = current_y - last_y_;
            double distance = std::sqrt(dx * dx + dy * dy);
            
            if (distance >= min_distance_)
            {
                should_log = true;
            }
        }
        
        if (should_log)
        {
            // Update last logged position
            last_x_ = current_x;
            last_y_ = current_y;
            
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
    }
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "pose_data_logger");
    
    PoseDataLogger logger;
    
    ros::spin();
    
    return 0;
}
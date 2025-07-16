#include <ros/ros.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/PoseStamped.h>
#include <std_msgs/Header.h>
#include <pathplanner/FrenetTrajectory.h>
#include <pathplanner/TrajectoryPoint.h>

class TrajectoryToPath
{
public:
    TrajectoryToPath()
    {
        ros::NodeHandle nh;

        path_pub_ = nh.advertise<nav_msgs::Path>("/trajectory_path", 1);
        traj_sub_ = nh.subscribe("/trajectory", 1, &TrajectoryToPath::trajectoryCallback, this);

        ROS_INFO("Trajectory to Path (C++) node initialized.");
    }

private:
    ros::Publisher path_pub_;
    ros::Subscriber traj_sub_;

    void trajectoryCallback(const pathplanner::FrenetTrajectory::ConstPtr& msg)
    {
        nav_msgs::Path path;
        path.header.stamp = ros::Time::now();
        path.header.frame_id = msg->header.frame_id;

        for (const auto& pt : msg->points)
        {
            geometry_msgs::PoseStamped pose;
            pose.header = path.header;
            pose.pose.position.x = pt.x;
            pose.pose.position.y = pt.y;
            pose.pose.position.z = 0.0;
            // Orientation is optional. Leaving as identity.

            path.poses.push_back(pose);
        }

        path_pub_.publish(path);
    }
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "trajectory_to_path_cpp");

    TrajectoryToPath converter;

    ros::spin();
    return 0;
}
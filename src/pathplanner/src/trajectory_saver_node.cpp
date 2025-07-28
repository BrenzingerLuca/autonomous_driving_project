/**
 * trajectory_saver_node.cpp
 * 
 * Node to save and republish trajectories from the frenet optimal planner
 * Listens to /local_planner/current_trajectory and /local_planner/next_trajectory
 * Records all trajectories and republishes them
 */

#include <ros/ros.h>
#include <nav_msgs/Path.h>
#include <memory>
#include <vector>
#include <mutex>

class TrajectorySaver
{
public:
  TrajectorySaver() : nh_("~")
  {
    // Get parameters
    std::string curr_traj_topic, next_traj_topic;
    
    // Default topics
    nh_.param<std::string>("current_trajectory_topic", curr_traj_topic, "/local_planner/current_trajectory");
    nh_.param<std::string>("next_trajectory_topic", next_traj_topic, "/local_planner/next_trajectory");
    
    // Publishers for the last trajectory received
    last_curr_traj_pub_ = nh_.advertise<nav_msgs::Path>("last_current_trajectory", 1, true); // latched
    last_next_traj_pub_ = nh_.advertise<nav_msgs::Path>("last_next_trajectory", 1, true);   // latched
    
    // Publishers for all trajectories received
    all_curr_traj_pub_ = nh_.advertise<nav_msgs::Path>("all_current_trajectories", 1, true); // latched
    all_next_traj_pub_ = nh_.advertise<nav_msgs::Path>("all_next_trajectories", 1, true);    // latched
    
    // Subscribers
    curr_traj_sub_ = nh_.subscribe(curr_traj_topic, 10, &TrajectorySaver::currentTrajectoryCallback, this);
    next_traj_sub_ = nh_.subscribe(next_traj_topic, 10, &TrajectorySaver::nextTrajectoryCallback, this);
    
    // Initialize the combined trajectories
    all_curr_trajectories_.header.frame_id = "map";
    all_next_trajectories_.header.frame_id = "map";
    
    ROS_INFO("Trajectory Saver Node initialized!");
    ROS_INFO("Listening to current trajectories on: %s", curr_traj_topic.c_str());
    ROS_INFO("Listening to next trajectories on: %s", next_traj_topic.c_str());
  }
  
private:
  ros::NodeHandle nh_;
  
  // Publishers
  ros::Publisher last_curr_traj_pub_;
  ros::Publisher last_next_traj_pub_;
  ros::Publisher all_curr_traj_pub_;
  ros::Publisher all_next_traj_pub_;
  
  // Subscribers
  ros::Subscriber curr_traj_sub_;
  ros::Subscriber next_traj_sub_;
  
  // Saved trajectories
  nav_msgs::Path last_curr_trajectory_;
  nav_msgs::Path last_next_trajectory_;
  nav_msgs::Path all_curr_trajectories_;
  nav_msgs::Path all_next_trajectories_;
  
  // Mutex for thread safety
  std::mutex curr_traj_mutex_;
  std::mutex next_traj_mutex_;
  
  void currentTrajectoryCallback(const nav_msgs::Path::ConstPtr& path)
  {
    // Ignore empty trajectories
    if (path->poses.empty()) {
      return;
    }
    
    std::lock_guard<std::mutex> lock(curr_traj_mutex_);
    
    // Save the last current trajectory
    last_curr_trajectory_ = *path;
    
    // Add this trajectory to the combined trajectory
    all_curr_trajectories_.header.stamp = ros::Time::now();
    
    // Add all poses from this trajectory to the combined one
    for (const auto& pose : path->poses)
    {
      all_curr_trajectories_.poses.push_back(pose);
    }
    
    // Publish both trajectories
    last_curr_traj_pub_.publish(last_curr_trajectory_);
    all_curr_traj_pub_.publish(all_curr_trajectories_);
    
    ROS_INFO("Current trajectory received with %zu poses. Total poses saved: %zu", 
              path->poses.size(), all_curr_trajectories_.poses.size());
  }
  
  void nextTrajectoryCallback(const nav_msgs::Path::ConstPtr& path)
  {
    // Ignore empty trajectories
    if (path->poses.empty()) {
      return;
    }
    
    std::lock_guard<std::mutex> lock(next_traj_mutex_);
    
    // Save the last next trajectory
    last_next_trajectory_ = *path;
    
    // Add this trajectory to the combined trajectory
    all_next_trajectories_.header.stamp = ros::Time::now();
    
    // Add all poses from this trajectory to the combined one
    for (const auto& pose : path->poses)
    {
      all_next_trajectories_.poses.push_back(pose);
    }
    
    // Publish both trajectories
    last_next_traj_pub_.publish(last_next_trajectory_);
    all_next_traj_pub_.publish(all_next_trajectories_);
    
    ROS_INFO("Next trajectory received with %zu poses. Total poses saved: %zu", 
              path->poses.size(), all_next_trajectories_.poses.size());
  }
};

int main(int argc, char **argv)
{
  ros::init(argc, argv, "trajectory_saver_node");
  
  TrajectorySaver trajectory_saver;
  
  ros::spin();
  
  return 0;
}

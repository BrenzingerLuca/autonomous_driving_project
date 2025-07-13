#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <simulation/VehicleControl.h>
#include <pathplanner/FrenetTrajectory.h>
#include <std_msgs/Bool.h>  // include for Bool message
#include "pid_controller.h"

class PIDControllerNode {
public:
    PIDControllerNode() : nh_("~"), trajectory_received_(false), external_brake_(false) {
        // Parameters
        double lateral_kp, lateral_ki, lateral_kd;
        double longitudinal_kp, longitudinal_ki, longitudinal_kd;
        double lookahead_distance, wheelbase;
        double max_steering_output, max_throttle_output, max_brake_output;
        
        nh_.param("lateral_kp", lateral_kp, 1.7);
        nh_.param("lateral_ki", lateral_ki, 0.01);
        nh_.param("lateral_kd", lateral_kd, 0.3);
        
        nh_.param("longitudinal_kp", longitudinal_kp, 0.6);
        nh_.param("longitudinal_ki", longitudinal_ki, 0.02);
        nh_.param("longitudinal_kd", longitudinal_kd, 0.08);
        
        nh_.param("lookahead_distance", lookahead_distance, 20.0);
        nh_.param("wheelbase", wheelbase, 2.63);
        
        nh_.param("max_steering_output", max_steering_output, 1.0);
        nh_.param("max_throttle_output", max_throttle_output, 0.8);
        nh_.param("max_brake_output", max_brake_output, 1.0);
        
        // Configure controller
        controller_.setLateralPIDGains(lateral_kp, lateral_ki, lateral_kd);
        controller_.setLongitudinalPIDGains(longitudinal_kp, longitudinal_ki, longitudinal_kd);
        controller_.setLookaheadDistance(lookahead_distance);
        controller_.setWheelbase(wheelbase);
        controller_.setControlLimits(max_steering_output, max_throttle_output, max_brake_output);
        
        // Publishers and Subscribers
        control_pub_ = nh_.advertise<simulation::VehicleControl>("/car_command", 1);
        
        pose_sub_ = nh_.subscribe("/Unity_ROS_message_Rx/OurCar/CoM/pose", 1, 
                                 &PIDControllerNode::poseCallback, this);
        velocity_sub_ = nh_.subscribe("/Unity_ROS_message_Rx/OurCar/CoM/velocity", 1, 
                                     &PIDControllerNode::velocityCallback, this);
        trajectory_sub_ = nh_.subscribe("/trajectory", 1, 
                                       &PIDControllerNode::trajectoryCallback, this);
        
        // Subscribe to external brake command
        brake_sub_ = nh_.subscribe("/decisionmaker/brake_command", 1,
                                  &PIDControllerNode::brakeCommandCallback, this);
        
        // Control timer
        control_timer_ = nh_.createTimer(ros::Duration(0.05), // 20Hz
                                        &PIDControllerNode::controlLoop, this);
        
        ROS_INFO("PID Controller Node initialized");
        ROS_INFO("Lateral PID gains: kp=%.3f, ki=%.3f, kd=%.3f", lateral_kp, lateral_ki, lateral_kd);
        ROS_INFO("Longitudinal PID gains: kp=%.3f, ki=%.3f, kd=%.3f", longitudinal_kp, longitudinal_ki, longitudinal_kd);
        ROS_INFO("Lookahead distance: %.2f m", lookahead_distance);
        ROS_INFO("Control limits - Steering: %.2f, Throttle: %.2f, Brake: %.2f", 
                 max_steering_output, max_throttle_output, max_brake_output);
    }

private:
    ros::NodeHandle nh_;
    
    // Publishers and Subscribers
    ros::Publisher control_pub_;
    ros::Subscriber pose_sub_;
    ros::Subscriber velocity_sub_;
    ros::Subscriber trajectory_sub_;
    ros::Subscriber brake_sub_;   // new subscriber
    ros::Timer control_timer_;
    
    // Controller
    VehiclePIDController controller_;
    
    // State variables
    geometry_msgs::PoseStamped current_pose_;
    geometry_msgs::TwistStamped current_velocity_;
    pathplanner::FrenetTrajectory current_trajectory_;
    bool trajectory_received_;
    bool external_brake_;  // store external brake command
    
    void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
        current_pose_ = *msg;
    }
    
    void velocityCallback(const geometry_msgs::TwistStamped::ConstPtr& msg) {
        current_velocity_ = *msg;
    }
    
    void trajectoryCallback(const pathplanner::FrenetTrajectory::ConstPtr& msg) {
        current_trajectory_ = *msg;
        trajectory_received_ = true;
        ROS_INFO_ONCE("Trajectory received with %zu points", msg->points.size());
    }
    
    void brakeCommandCallback(const std_msgs::Bool::ConstPtr& msg) {
        external_brake_ = msg->data;
        ROS_INFO("[PIDController] External brake command: %s", external_brake_ ? "TRUE" : "FALSE");
    }
    
    void controlLoop(const ros::TimerEvent& event) {
        if (!trajectory_received_) {
            ROS_WARN_THROTTLE(5.0, "No trajectory received yet");
            return;
        }
        
        if (current_trajectory_.points.empty()) {
            ROS_WARN_THROTTLE(5.0, "Empty trajectory");
            return;
        }
        
        simulation::VehicleControl control_msg = controller_.calculateControl(
            current_pose_, current_velocity_, current_trajectory_);
        
        // Override control command to brake if external_brake_ is true
        if (external_brake_) {
            control_msg.Throttle = 0.0;
            control_msg.Brake = 1.0;  // full brake
            ROS_INFO_THROTTLE(1.0, "[PIDController] Overriding control: BRAKE ACTIVE");
        }
        
        control_pub_.publish(control_msg);
        
        ROS_DEBUG("Control output - Steering: %.3f, Throttle: %.3f, Brake: %.3f",
                  control_msg.Steering, control_msg.Throttle, control_msg.Brake);
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "pid_controller_node");
    
    try {
        PIDControllerNode controller_node;
        ros::spin();
    } catch (const std::exception& e) {
        ROS_ERROR("PID Controller Node failed: %s", e.what());
        return 1;
    }
    
    return 0;
}

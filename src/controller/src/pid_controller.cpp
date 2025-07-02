#include "pid_controller.h"
#include <algorithm>
#include <limits>

// PID Class Implementation
PID::PID(double kp, double ki, double kd, double min_output, double max_output)
    : kp_(kp), ki_(ki), kd_(kd), min_output_(min_output), max_output_(max_output),
      previous_error_(0.0), integral_(0.0), first_run_(true) {}

double PID::calculate(double setpoint, double process_variable, double dt) {
    double error = setpoint - process_variable;
    
    if (first_run_) {
        previous_error_ = error;
        first_run_ = false;
    }
    
    // Proportional term
    double proportional = kp_ * error;
    
    // Integral term
    integral_ += error * dt;
    double integral_term = ki_ * integral_;
    
    // Derivative term
    double derivative = 0.0;
    if (dt > 0.0) {
        derivative = kd_ * (error - previous_error_) / dt;
    }
    
    // Calculate output
    double output = proportional + integral_term + derivative;
    
    // Apply limits
    output = std::max(min_output_, std::min(max_output_, output));
    
    // Anti-windup: reset integral if output is saturated
    if (output == max_output_ || output == min_output_) {
        integral_ -= error * dt;
    }
    
    previous_error_ = error;
    return output;
}

void PID::reset() {
    previous_error_ = 0.0;
    integral_ = 0.0;
    first_run_ = true;
}

void PID::setGains(double kp, double ki, double kd) {
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
}

void PID::setLimits(double min_output, double max_output) {
    min_output_ = min_output;
    max_output_ = max_output;
}

// VehiclePIDController Implementation
VehiclePIDController::VehiclePIDController()
    : lateral_pid_(1.0, 0.0, 0.1, -1.0, 1.0),
      longitudinal_pid_(0.5, 0.0, 0.05, -1.0, 1.0),
      wheelbase_(2.63),
      lookahead_distance_(6.0),
      max_steering_output_(1.0),
      max_throttle_output_(0.8),
      max_brake_output_(1.0) {}

VehiclePIDController::~VehiclePIDController() {}

simulation::VehicleControl VehiclePIDController::calculateControl(
    const geometry_msgs::PoseStamped& current_pose,
    const geometry_msgs::TwistStamped& current_velocity,
    const pathplanner::FrenetTrajectory& trajectory) {
    
    simulation::VehicleControl control_msg;
    control_msg.Throttle = 0.0;
    control_msg.Steering = 0.0;
    control_msg.Brake = 0.0;
    control_msg.Reserved = 0.0;
    
    if (trajectory.points.empty()) {
        ROS_WARN("Empty trajectory received");
        return control_msg;
    }
    
    // Find closest and lookahead points
    pathplanner::TrajectoryPoint closest_point = findClosestPoint(current_pose, trajectory);
    size_t closest_idx = 0;
    
    // Find index of closest point for lookahead calculation
    for (size_t i = 0; i < trajectory.points.size(); ++i) {
        if (calculateDistance(trajectory.points[i].x, trajectory.points[i].y,
                            closest_point.x, closest_point.y) < 0.1) {
            closest_idx = i;
            break;
        }
    }
    
    pathplanner::TrajectoryPoint lookahead_point = findLookaheadPoint(current_pose, trajectory, closest_idx);
    
    // Calculate lateral control (steering)
    double cross_track_error = calculateCrossTrackError(current_pose, closest_point);
    double heading_error = calculateHeadingError(current_pose, lookahead_point);
    
    // Combined error for lateral control
    double lateral_error = cross_track_error + 0.5 * heading_error;
    
    static ros::Time last_time = ros::Time::now();
    ros::Time current_time = ros::Time::now();
    double dt = (current_time - last_time).toSec();
    if (dt <= 0.0) dt = 0.05; // Default 20Hz
    
    double steering_output = lateral_pid_.calculate(0.0, lateral_error, dt);
    control_msg.Steering = std::max(-max_steering_output_, std::min(max_steering_output_, steering_output));
    
    // Calculate longitudinal control (throttle/brake)
    double current_speed = sqrt(pow(current_velocity.twist.linear.x, 2) + 
                               pow(current_velocity.twist.linear.y, 2));
    double target_speed = lookahead_point.v;
    
    double speed_error = target_speed - current_speed;
    double throttle_output = longitudinal_pid_.calculate(target_speed, current_speed, dt);
    
    if (throttle_output > 0.0) {
        control_msg.Throttle = std::max(0.0, std::min(max_throttle_output_, throttle_output));
        control_msg.Brake = 0.0;
    } else {
        control_msg.Throttle = 0.0;
        control_msg.Brake = std::max(0.0, std::min(max_brake_output_, -throttle_output));
    }
    
    last_time = current_time;
    
    ROS_DEBUG("PID Control - Steering: %.3f, Throttle: %.3f, Brake: %.3f", 
              control_msg.Steering, control_msg.Throttle, control_msg.Brake);
    
    return control_msg;
}

void VehiclePIDController::setLateralPIDGains(double kp, double ki, double kd) {
    lateral_pid_.setGains(kp, ki, kd);
}

void VehiclePIDController::setLongitudinalPIDGains(double kp, double ki, double kd) {
    longitudinal_pid_.setGains(kp, ki, kd);
}

void VehiclePIDController::setLookaheadDistance(double distance) {
    lookahead_distance_ = distance;
}

void VehiclePIDController::setWheelbase(double wheelbase) {
    wheelbase_ = wheelbase;
}

void VehiclePIDController::setControlLimits(double max_steering, double max_throttle, double max_brake) {
    max_steering_output_ = max_steering;
    max_throttle_output_ = max_throttle;
    max_brake_output_ = max_brake;
}

pathplanner::TrajectoryPoint VehiclePIDController::findClosestPoint(
    const geometry_msgs::PoseStamped& pose,
    const pathplanner::FrenetTrajectory& trajectory) {
    
    double min_distance = std::numeric_limits<double>::max();
    pathplanner::TrajectoryPoint closest_point;
    
    for (const auto& point : trajectory.points) {
        double distance = calculateDistance(pose.pose.position.x, pose.pose.position.y,
                                          point.x, point.y);
        if (distance < min_distance) {
            min_distance = distance;
            closest_point = point;
        }
    }
    
    return closest_point;
}

pathplanner::TrajectoryPoint VehiclePIDController::findLookaheadPoint(
    const geometry_msgs::PoseStamped& pose,
    const pathplanner::FrenetTrajectory& trajectory,
    size_t closest_idx) {
    
    // Start from closest point and find point at lookahead distance
    for (size_t i = closest_idx; i < trajectory.points.size(); ++i) {
        double distance = calculateDistance(pose.pose.position.x, pose.pose.position.y,
                                          trajectory.points[i].x, trajectory.points[i].y);
        if (distance >= lookahead_distance_) {
            return trajectory.points[i];
        }
    }
    
    // If no point found at lookahead distance, return last point
    return trajectory.points.back();
}

double VehiclePIDController::calculateCrossTrackError(
    const geometry_msgs::PoseStamped& pose,
    const pathplanner::TrajectoryPoint& target_point) {
    
    // Simple cross-track error calculation
    double dx = target_point.x - pose.pose.position.x;
    double dy = target_point.y - pose.pose.position.y;
    
    // Get vehicle heading
    double vehicle_yaw = atan2(2.0 * (pose.pose.orientation.w * pose.pose.orientation.z +
                                     pose.pose.orientation.x * pose.pose.orientation.y),
                              1.0 - 2.0 * (pose.pose.orientation.y * pose.pose.orientation.y +
                                           pose.pose.orientation.z * pose.pose.orientation.z));
    
    // Cross-track error is the perpendicular distance to the path
    double cross_track_error = -dx * sin(vehicle_yaw) + dy * cos(vehicle_yaw);
    
    return cross_track_error;
}

double VehiclePIDController::calculateHeadingError(
    const geometry_msgs::PoseStamped& pose,
    const pathplanner::TrajectoryPoint& target_point) {
    
    // Get vehicle heading
    double vehicle_yaw = atan2(2.0 * (pose.pose.orientation.w * pose.pose.orientation.z +
                                     pose.pose.orientation.x * pose.pose.orientation.y),
                              1.0 - 2.0 * (pose.pose.orientation.y * pose.pose.orientation.y +
                                           pose.pose.orientation.z * pose.pose.orientation.z));
    
    double heading_error = normalizeAngle(target_point.theta - vehicle_yaw);
    
    return heading_error;
}

double VehiclePIDController::normalizeAngle(double angle) {
    while (angle > M_PI) angle -= 2.0 * M_PI;
    while (angle < -M_PI) angle += 2.0 * M_PI;
    return angle;
}

double VehiclePIDController::calculateDistance(double x1, double y1, double x2, double y2) {
    return sqrt((x2 - x1) * (x2 - x1) + (y2 - y1) * (y2 - y1));
}

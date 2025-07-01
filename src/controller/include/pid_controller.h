#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <simulation/VehicleControl.h>
#include <pathplanner/FrenetTrajectory.h>
#include <pathplanner/TrajectoryPoint.h>
#include <vector>
#include <cmath>

/**
 * Simple PID controller class
 */
class PID {
public:
    PID(double kp = 0.0, double ki = 0.0, double kd = 0.0, 
        double min_output = -1.0, double max_output = 1.0);
    
    double calculate(double setpoint, double process_variable, double dt);
    void reset();
    void setGains(double kp, double ki, double kd);
    void setLimits(double min_output, double max_output);

private:
    double kp_, ki_, kd_;
    double min_output_, max_output_;
    double previous_error_;
    double integral_;
    bool first_run_;
};

/**
 * Vehicle PID Controller for trajectory following
 */
class VehiclePIDController {
public:
    VehiclePIDController();
    ~VehiclePIDController();
    
    // Main control calculation
    simulation::VehicleControl calculateControl(
        const geometry_msgs::PoseStamped& current_pose,
        const geometry_msgs::TwistStamped& current_velocity,
        const pathplanner::FrenetTrajectory& trajectory
    );
    
    // Parameter setting
    void setLateralPIDGains(double kp, double ki, double kd);
    void setLongitudinalPIDGains(double kp, double ki, double kd);
    void setLookaheadDistance(double distance);
    void setWheelbase(double wheelbase);
    void setControlLimits(double max_steering, double max_throttle, double max_brake);

private:
    // PID controllers
    PID lateral_pid_;
    PID longitudinal_pid_;
    
    // Vehicle parameters
    double wheelbase_;
    double lookahead_distance_;
    
    // Control limits (normalized to VehicleControl.msg range)
    double max_steering_output_;
    double max_throttle_output_;
    double max_brake_output_;
    
    // Helper functions
    pathplanner::TrajectoryPoint findClosestPoint(
        const geometry_msgs::PoseStamped& pose,
        const pathplanner::FrenetTrajectory& trajectory
    );
    
    pathplanner::TrajectoryPoint findLookaheadPoint(
        const geometry_msgs::PoseStamped& pose,
        const pathplanner::FrenetTrajectory& trajectory,
        size_t closest_idx
    );
    
    double calculateCrossTrackError(
        const geometry_msgs::PoseStamped& pose,
        const pathplanner::TrajectoryPoint& target_point
    );
    
    double calculateHeadingError(
        const geometry_msgs::PoseStamped& pose,
        const pathplanner::TrajectoryPoint& target_point
    );
    
    double normalizeAngle(double angle);
    double calculateDistance(double x1, double y1, double x2, double y2);
};

#endif // PID_CONTROLLER_H

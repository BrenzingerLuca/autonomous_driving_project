#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float32MultiArray.h>
#include <decisionmaker/BrakeCmd.h>
#include <perception/CarArray.h>
#include <perception/TrafficLightArray.h>
#include <cmath>
#include <deque>
#include <limits>
#include <vector>

// DecisionMaker class controls brake decisions based on traffic light and car detection.
class DecisionMaker {
 public:
  explicit DecisionMaker(ros::NodeHandle& nh)
      : brake_client_(nh.serviceClient<decisionmaker::BrakeCmd>("/decisionmaker/brake_cmd")),
        red_frames_threshold_(5),
        green_frames_threshold_(5),
        center_tolerance_(30.0),
        brake_command_(false),
        car_brake_(false),
        traffic_brake_(false),
        traffic_light_status_red_(false),
        car_distance_threshold_(5.0),
        car_center_tolerance_(1.0),
        traffic_light_distance_threshold_(25.0) {
    // Subscribe to traffic light status
    traffic_sub_ = nh.subscribe(
        "/perception/traffic_light_estimator/traffic_light_status", 10,
        &DecisionMaker::TrafficCallback, this);

    // Subscribe to detected car positions
    car_pos_sub_ = nh.subscribe(
        "/perception/car_position_detector/car_positions", 10,
        &DecisionMaker::CarCallback, this);
  }

 private:
  // ROS Subscribers and Publisher
  ros::Subscriber traffic_sub_;
  ros::Subscriber car_pos_sub_;
  ros::ServiceClient brake_client_;

  // History of detected red traffic light frames
  std::deque<bool> red_frame_history_;

  // Thresholds for decision making
  int red_frames_threshold_;
  int green_frames_threshold_;
  float center_tolerance_;           // Tolerance for lateral center position (%)
  float car_distance_threshold_;     // Max distance to consider for braking (meters)
  float car_center_tolerance_;       // Max lateral offset to consider for central detection (meters)
  float traffic_light_distance_threshold_; // Max distance to consider traffic light for braking (meters)

  // Internal state
  bool brake_command_;
  bool car_brake_;
  bool traffic_brake_;
  bool traffic_light_status_red_;

  // Callback for traffic light messages
  void TrafficCallback(const perception::TrafficLightArray::ConstPtr& msg) {
    if (msg->traffic_lights.empty()) return;

    float min_abs_rel_x = std::numeric_limits<float>::max();
    int best_status = -1;
    float closest_distance = std::numeric_limits<float>::max();

    // Find the traffic light status closest to the ego car's center
    for (const auto& light : msg->traffic_lights) {
      int status_numeric = light.status_numeric; // 0: red, 1: green
      float rel_x_percent = light.lateral_offset_percent;
      float distance = light.distance_from_ego_car;

      if (std::abs(rel_x_percent) < min_abs_rel_x) {
        min_abs_rel_x = std::abs(rel_x_percent);
        best_status = status_numeric;
        closest_distance = distance;
      }
    }

    // If traffic light is not centered, assume green (safe)
    if (min_abs_rel_x > center_tolerance_) {
      best_status = 1;
    }

    bool is_red = (best_status == 0);
    traffic_light_status_red_ = is_red;  // Store status independent of distance

    // Update history of red frames
    red_frame_history_.push_back(is_red);
    if (red_frame_history_.size() > 10) {
      red_frame_history_.pop_front();
    }

    // Count occurrences of red and green
    int red_count = 0;
    int green_count = 0;
    for (bool val : red_frame_history_) {
      if (val)
        red_count++;
      else
        green_count++;
    }

    // Determine traffic light brake status based on hysteresis
    bool traffic_light_brake_status = false;
    if (red_count >= red_frames_threshold_) {
      traffic_light_brake_status = true;
    } else if (green_count >= green_frames_threshold_) {
      traffic_light_brake_status = false;
    } else {
      traffic_light_brake_status = traffic_brake_;  // Keep current state
    }

    // Apply distance check as final condition
    if (traffic_light_brake_status && closest_distance <= traffic_light_distance_threshold_) {
      traffic_brake_ = true;
    } else {
      traffic_brake_ = false;
    }

    UpdateBrakeDecision();

    ROS_INFO("[DM] Traffic Light: abs(rel_x)=%.2f%%, Status=%s, Distance=%.2fm, Brake(TL)=%s",
             min_abs_rel_x,
             is_red ? "RED" : "GREEN",
             closest_distance,
             traffic_brake_ ? "TRUE" : "FALSE");
  }

  // Callback for car detection messages
  void CarCallback(const perception::CarArray::ConstPtr& msg) {
    car_brake_ = false;
    
    constexpr float kConfidenceThreshold = 0.5;

    // Parse each detected car's data
    for (const auto& car : msg->cars) {
      float conf = car.confidence;
      float dist = car.distance_from_ego_car;
      float x = car.lateral_offset_from_ego_car;
      float speed = car.speed;
      int car_id = car.id;

      if (conf < kConfidenceThreshold) {
        ROS_INFO("[DM] Car %d ignored due to low confidence: conf=%.2f", car_id, conf);
        continue;
      }

      if (std::abs(x) < car_center_tolerance_ && dist < car_distance_threshold_) {
        car_brake_ = true;
        ROS_INFO("[DM] Car %d centrally detected ahead: conf=%.2f, x=%.2f m, dist=%.2f m → Brake(Car)=TRUE",
                 car_id, conf, x, dist);
        break;
      } else {
        ROS_INFO("[DM] Car %d detected but outside braking range: conf=%.2f, x=%.2f m, dist=%.2f m → Brake(Car)=FALSE",
                 car_id, conf, x, dist);
      }
    }

    UpdateBrakeDecision();
  }

  // Determines whether to publish a brake command
  void UpdateBrakeDecision() {
    bool should_brake = traffic_brake_ || car_brake_;

    if (should_brake != brake_command_) {
      brake_command_ = should_brake;
      decisionmaker::BrakeCmd srv;
      srv.request.brake_cmd = brake_command_;
      if (brake_client_.call(srv)) {
        ROS_INFO("[DM] Brake Decision: %s (service success=%s)", brake_command_ ? "TRUE" : "FALSE", srv.response.success ? "TRUE" : "FALSE");
      } else {
        ROS_WARN("[DM] BrakeCmd service call failed!");
      }
    }
  }
};

// Entry point for the ROS node
int main(int argc, char** argv) {
  ros::init(argc, argv, "decision_maker_node");
  ros::NodeHandle nh;

  DecisionMaker decision_maker(nh);

  ros::spin();
  return 0;
}

#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float32MultiArray.h>
#include <decisionmaker/BrakeCmd.h>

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
        center_tolerance_(20.0),
        brake_command_(false),
        car_brake_(false),
        traffic_brake_(false),
        car_distance_threshold_(5.0),
        car_center_tolerance_(1.5) {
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

  // Internal state
  bool brake_command_;
  bool car_brake_;
  bool traffic_brake_;

  // Callback for traffic light messages
  void TrafficCallback(const std_msgs::Float32MultiArray::ConstPtr& msg) {
    if (msg->data.size() < 8) return;

    float min_abs_rel_x = std::numeric_limits<float>::max();
    float best_status = -1.0;

    // Find the traffic light status closest to the ego car's center
    for (size_t i = 0; i + 7 < msg->data.size(); i += 8) {
      float status = msg->data[i + 1];       // 0: red, 1: green
      float rel_x_percent = msg->data[i + 2]; // Relative x position in %

      if (std::abs(rel_x_percent) < min_abs_rel_x) {
        min_abs_rel_x = std::abs(rel_x_percent);
        best_status = status;
      }
    }

    // If traffic light is not centered, assume green (safe)
    if (min_abs_rel_x > center_tolerance_) {
      best_status = 1.0;
    }

    bool is_red = (best_status == 0.0);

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

    // Apply hysteresis to avoid flickering brake state
    if (red_count >= red_frames_threshold_) {
      traffic_brake_ = true;
    } else if (green_count >= green_frames_threshold_) {
      traffic_brake_ = false;
    }

    UpdateBrakeDecision();

    ROS_INFO("[DM] Traffic Light: abs(rel_x)=%.2f%%, Status=%s → Brake(TL)=%s",
             min_abs_rel_x,
             is_red ? "RED" : "GREEN",
             traffic_brake_ ? "TRUE" : "FALSE");
  }

  // Callback for car detection messages
  void CarCallback(const std_msgs::Float32MultiArray::ConstPtr& msg) {
    car_brake_ = false;

    const std::vector<float>& data = msg->data;
    constexpr float kConfidenceThreshold = 0.5;

    // Parse each detected car's data
    for (size_t i = 0; i + 5 < data.size(); i += 6) {
      float conf = data[i];         // Confidence
      float dist = data[i + 1];     // Distance from ego car (m)
      float x = data[i + 2];        // Lateral offset (m)
      float speed = data[i + 5];    // Speed of the detected car (optional)

      if (conf < kConfidenceThreshold) {
        ROS_INFO("[DM] Car ignored due to low confidence: conf=%.2f", conf);
        continue;
      }

      if (std::abs(x) < car_center_tolerance_ && dist < car_distance_threshold_) {
        car_brake_ = true;
        ROS_INFO("[DM] Car centrally detected ahead: conf=%.2f, x=%.2f m, dist=%.2f m → Brake(Car)=TRUE",
                 conf, x, dist);
        break;
      } else {
        ROS_INFO("[DM] Car detected but outside braking range: conf=%.2f, x=%.2f m, dist=%.2f m → Brake(Car)=FALSE",
                 conf, x, dist);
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

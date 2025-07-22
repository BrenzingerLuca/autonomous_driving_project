# DecisionMaker Package README

---

This README provides a comprehensive overview of the `decisionmaker` package, its general functionality, and a detailed breakdown of its launch files and nodes.

## General Functionality

The `decisionmaker` package is a critical safety component of the autonomous driving system, responsible for making intelligent braking decisions based on perception inputs. Its primary functions include:

* **Traffic Light Analysis**: Processes traffic light detection data to determine when to stop at red lights with hysteresis filtering to avoid false triggers.
* **Vehicle Collision Avoidance**: Monitors detected vehicles ahead and applies emergency braking when cars are too close in the ego vehicle's path.
* **Multi-Modal Decision Fusion**: Combines both traffic light and vehicle detection inputs to make unified braking decisions.
* **Hysteresis Filtering**: Implements frame-based filtering to prevent erratic braking behavior from noisy sensor data.
* **Safety-First Logic**: Prioritizes safety by applying brakes when either traffic lights or vehicle proximity indicate danger.

This package serves as the critical decision layer between perception and vehicle control, ensuring safe autonomous driving behavior.

---

## Launch Files

### `decisionmaker.launch`

This launch file starts the `decision_maker_node` with configurable parameters for fine-tuning braking behavior.

#### Arguments

* `stop_duration` (default: `5.0` seconds): Duration to maintain braking state when triggered.
* `cooldown_duration` (default: `10.0` seconds): Cooldown period after braking before re-evaluating conditions.

#### Example Usage

```bash
roslaunch decisionmaker decisionmaker.launch
```

```bash
# Launch with custom parameters
roslaunch decisionmaker decisionmaker.launch stop_duration:=3.0 cooldown_duration:=8.0
```

---

## Nodes

### `decision_maker_node` (C++)

The core decision-making node that processes perception inputs and generates brake commands. It implements sophisticated logic with hysteresis filtering to ensure stable and safe braking decisions.

#### Subscribed Topics

* `/perception/traffic_light_estimator/traffic_light_status` (`perception/TrafficLightArray`): Array of detected traffic lights with their status, position, and confidence data.
* `/perception/car_position_detector/car_positions` (`perception/CarArray`): Array of detected vehicles with their 3D positions, velocities, and confidence scores.

#### Published Topics

* `/decisionmaker/brake_command` (`std_msgs/Bool`): Boolean command indicating whether the vehicle should apply brakes (`true`) or release them (`false`).

#### Parameters

* `red_frames_threshold` (default: `5`): Number of consecutive red light detections required before triggering traffic light braking.
* `green_frames_threshold` (default: `5`): Number of consecutive green light detections required before releasing traffic light braking.
* `center_tolerance` (default: `20.0`): Tolerance for lateral center position in percentage for traffic light relevance.
* `car_distance_threshold` (default: `5.0`): Maximum distance in meters to consider vehicles for collision avoidance.
* `car_center_tolerance` (default: `1.5`): Maximum lateral offset in meters to consider vehicles as centrally positioned.

#### Decision Logic

**Traffic Light Processing:**
1. Finds the traffic light closest to the ego vehicle's center line
2. Ignores traffic lights beyond the `center_tolerance` threshold
3. Applies hysteresis filtering over multiple frames to avoid flickering
4. Maintains a history of the last 10 frames for statistical analysis

**Vehicle Collision Avoidance:**
1. Filters vehicles by confidence threshold (minimum 0.5)
2. Checks if vehicles are within `car_distance_threshold` and `car_center_tolerance`
3. Immediately triggers braking if any vehicle meets the criteria
4. Provides detailed logging for each detected vehicle

**Final Decision:**
- Applies braking if either traffic light logic OR vehicle collision avoidance indicates danger
- Only publishes brake commands when the decision state changes to minimize message traffic

---

## Development and Debugging

### Monitoring Decision State

```bash
# Watch brake commands
rostopic echo /decisionmaker/brake_command

# Monitor traffic light detections
rostopic echo /perception/traffic_light_estimator/traffic_light_status

# Monitor vehicle detections
rostopic echo /perception/car_position_detector/car_positions
```

### Tuning Parameters

The decision maker can be fine-tuned by adjusting ROS parameters:

```bash
# Adjust traffic light sensitivity
rosparam set /decision_maker_node/red_frames_threshold 3
rosparam set /decision_maker_node/center_tolerance 15.0

# Adjust vehicle collision thresholds
rosparam set /decision_maker_node/car_distance_threshold 8.0
rosparam set /decision_maker_node/car_center_tolerance 2.0
```
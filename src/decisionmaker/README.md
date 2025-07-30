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

---

## Launch Files

### `decisionmaker.launch`

This launch file starts the `decision_maker_node` with configurable output settings.

#### Arguments

* `output` (default: `screen`): Output type for decisionmaker nodes (screen, log, etc.)

**Example Usage:**

```bash
roslaunch decisionmaker decisionmaker.launch
```

---

## Nodes

### `decision_maker_node`

The main decision-making node that processes perception data and generates brake commands for safe autonomous driving.

#### Configuration Parameters

The following parameters are hardcoded in the node implementation:

* `red_frames_threshold`: Number of consecutive red light detections required to trigger braking (hardcoded: 5)
* `green_frames_threshold`: Number of consecutive green light detections required to release braking (hardcoded: 5)  
* `center_tolerance`: Lateral tolerance for traffic light center alignment in percentage (hardcoded: 30.0%)
* `car_distance_threshold`: Maximum distance to consider cars for braking in meters (hardcoded: 5.0m)
* `car_center_tolerance`: Maximum lateral offset for central car detection in meters (hardcoded: 1.0m)
* `traffic_light_distance_threshold`: Maximum distance to consider traffic lights for braking in meters (hardcoded: 25.0m)

#### Subscribed Topics

| Topic | Message Type | Description |
|-------|--------------|-------------|
| `/perception/traffic_light_estimator/traffic_light_status` | `perception/TrafficLightArray` | Traffic light detection data including status, position, and distance information |
| `/perception/car_position_detector/car_positions` | `perception/CarArray` | Detected vehicle positions with confidence, distance, and lateral offset data |

#### Services

| Service | Service Type | Description |
|---------|--------------|-------------|
| `/decisionmaker/brake_cmd` | `decisionmaker/BrakeCmd` | Service client for sending brake commands to the vehicle control system |

#### Decision Logic

The node implements a decision-making algorithm with the following features:

* **Hysteresis Filtering**: Uses frame-based counting to prevent oscillatory behavior from noisy sensor data
* **Multi-Condition Evaluation**: Separately evaluates traffic light and vehicle proximity conditions
* **Distance-Based Gating**: Traffic light braking only activates within e.g. 25 meters of the detected traffic light
* **Lateral Alignment Check**: Only considers traffic lights and vehicles that are sufficiently aligned with the ego vehicle's path
* **Confidence Filtering**: Ignores vehicle detections below 50% confidence threshold
* **Safety Priority**: Applies brakes when either traffic light or vehicle status indicate a break

#### Output Behavior

The node publishes brake commands only when the decision state changes, minimizing unnecessary communication overhead. Detailed logging provides real-time visibility into the decision-making process for debugging and monitoring purposes.

---

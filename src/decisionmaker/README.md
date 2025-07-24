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

**Example Usage:**

```bash
roslaunch decisionmaker decisionmaker.launch
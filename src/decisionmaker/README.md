# decisionmaker Package

---

## Overview

The `decisionmaker` package is responsible for making braking decisions in an autonomous vehicle based on traffic light status and detected vehicles ahead. It combines perception inputs to determine if the car should apply brakes.

## General Functionality

* **Subscribes** to traffic light detection data and vehicle positions from perception nodes.
* **Applies logic and hysteresis filtering** to avoid false braking triggers.
* **Publishes brake commands** to control the vehicle's braking system.
* **Ensures smooth and safe driving decisions** by considering both traffic lights and surrounding cars.

---

## Launch Files

### `decisionmaker.launch`

This launch file starts the `decision_maker_node`.

**Parameters:**

* `stop_duration` (default: `5.0` seconds): Duration to stop when braking.
* `cooldown_duration` (default: `10.0` seconds): Cooldown time after braking before re-evaluating.

**Example Usage:**

```bash
roslaunch decisionmaker decisionmaker.launch
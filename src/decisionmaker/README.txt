# Decision Maker Node

The **Decision Maker Node** is a ROS node designed to make autonomous braking decisions based on two primary sources of perception:
1. **Traffic Light Detection**
2. **Car Position Detection**

It combines both sources to determine whether the ego vehicle should initiate a braking action. The decision logic includes filtering, hysteresis, and spatial thresholding to ensure stable and safe behavior.

---

## General Functionality

- **Evaluates Traffic Light Status**:
  - Analyzes whether a red traffic light is directly in front of the ego vehicle.
  - Uses hysteresis to filter short-term misclassifications.
  
- **Analyzes Car Positions**:
  - Evaluates detected cars’ positions, distances, and confidence levels.
  - Determines if any car is too close and directly ahead of the ego vehicle.

- **Publishes Brake Command**:
  - If a red light or a car ahead meets braking criteria, a brake command is published.

---

## Node Name

```bash
decision_maker_node

# Controller Module

This module contains vehicle control algorithms for autonomous path following.

## 🎯 Current Controllers

### 1. PID Controller (`pid_controller_node`)
- **Lateral Control**: Cross-track error + heading error PID for steering
- **Longitudinal Control**: Speed error PID for throttle/brake
- **Algorithm**: Pure Pursuit + PID combination

## 📁 Directory Structure

```
src/controller/
├── src/
│   ├── pid_controller_node.cpp    # Main ROS node
│   └── pid_controller.cpp         # PID controller implementation
├── include/
│   └── pid_controller.h           # Header file
├── launch/
│   ├── pid_controller.launch      # PID controller launch
│   └── test_controller.launch     # Combined test launch
├── config/
│   └── pid_params.yaml           # PID tuning parameters
├── CMakeLists.txt
└── package.xml
```

## 🚀 Usage

### 1. Launch PID Controller Only
```bash
roslaunch controller pid_controller.launch
```

### 2. Launch Controller with Trajectory Poster
```bash
roslaunch controller test_controller.launch
```

### 3. Full System Test
```bash
# Terminal 1: Launch simulation
roslaunch simulation simulation.launch

# Terminal 2: Launch controller test
roslaunch controller test_controller.launch
```

## 🔧 Configuration

### PID Parameters (`config/pid_params.yaml`)

**Lateral Control (Steering):**
- `lateral_kp`: Proportional gain for cross-track error (default: 1.2)
- `lateral_ki`: Integral gain (default: 0.0)
- `lateral_kd`: Derivative gain for damping (default: 0.15)

**Longitudinal Control (Speed):**
- `longitudinal_kp`: Proportional gain for speed error (default: 0.6)
- `longitudinal_ki`: Integral gain (default: 0.02)
- `longitudinal_kd`: Derivative gain (default: 0.08)

**Vehicle Parameters:**
- `wheelbase`: Vehicle wheelbase in meters (default: 2.7)
- `lookahead_distance`: Path following lookahead distance (default: 6.0)

## 📡 ROS Interface

### Subscribed Topics
- `/Unity_ROS_message_Rx/OurCar/CoM/pose` (geometry_msgs/PoseStamped)
- `/Unity_ROS_message_Rx/OurCar/CoM/velocity` (geometry_msgs/TwistStamped)  
- `/trajectory` (pathplanner/FrenetTrajectory)

### Published Topics
- `/car_command` (simulation/VehicleControl)

## 🔧 Tuning Guide

### Start with these steps:
1. **Test lateral control**: Set `longitudinal_kp=0`, tune `lateral_kp` first
2. **Add damping**: Increase `lateral_kd` if oscillations occur
3. **Test longitudinal control**: Set `lateral_kp=0`, tune `longitudinal_kp`
4. **Combine**: Enable both controllers and fine-tune

### Common tuning issues:
- **Oscillations**: Reduce `kp`, increase `kd`
- **Slow response**: Increase `kp`
- **Steady-state error**: Increase `ki` (use sparingly)
- **Overshoot**: Reduce `kp`, increase `kd`

## 🚧 Future Extensions

- **LQR Controller**: Optimal control with vehicle dynamics model
- **MPC Controller**: Model Predictive Control for constraint handling
- **Adaptive Control**: Self-tuning PID parameters
- **Emergency Maneuvers**: Collision avoidance integration

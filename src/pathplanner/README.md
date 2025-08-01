# Pathplanner Package

Path planning module for the autonomous vehicle system. Provides multiple planning approaches including TEB planner, DWA planner, and Frenet-based planning with fallback trajectory support.

## Components

### Scripts
- `path_loader.py` - Loads reference paths from CSV files and publishes them as nav_msgs/Path
- `waypoint_poster.py` - Publishes sequential waypoints to guide global planners
- `planner_adapter.py` - Adapter node for integrating various planners with the system

### Launch Files
- `teb_planner.launch` - Main TEB (Time Elastic Band) planner configuration with Move Base
- `ros_dwa_planner.launch` - Dynamic Window Approach planner setup
- `frenet_planner.launch` - Frenet coordinate-based trajectory planner
- `path_poster.launch` - Standalone path loading and publishing
- `pathplanner.launch` - Combined pathplanner and waypoint poster

### Configuration
- `teb_local_planner_params.yaml` - TEB planner parameters for car-like robot behavior
- `frenet_planner_params.yaml` - Frenet planner configuration
- `waypoints.yaml` - Waypoint definitions for global planning

### Paths
- `octo_based/` - Fallback trajectories derived from octomap preprocessing
- `custom/` - Manually defined path segments
- Various trajectory logs and saved paths

## Usage

We recommend the TEB Planner, but both DWA and Frenet Planner can be tested.

### TEB Planner (Recommended)
```bash
roslaunch pathplanner teb_planner.launch
roslaunch pathplanner path_poster.launch
```

### DWA Planner
```bash
roslaunch pathplanner ros_dwa_planner.launch
roslaunch pathplanner path_poster.launch
```

### Frenet Planner
```bash
roslaunch pathplanner frenet_planner.launch
```

## Key Features

- **Multiple Planner Support**: TEB, DWA, and Frenet-based planning algorithms
- **Fallback Trajectories**: Pre-computed safe paths when real-time planning fails
- **Map Integration**: Uses filtered octomap data for obstacle avoidance
- **Car-like Constraints**: Configured for non-holonomic vehicle dynamics
- **Dynamic Obstacle Handling**: Real-time obstacle detection and avoidance

## Dependencies

- move_base
- teb_local_planner
- frenet_optimal_planner
- autoware_msgs
- Standard ROS navigation stack

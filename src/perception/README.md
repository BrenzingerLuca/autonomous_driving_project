# Perception Module

## Overview

The perception module provides coordinate frame transformations and occupancy mapping for the autonomous vehicle's sensor system. It processes depth camera data to create 2D occupancy grids for path planning.

## Components

### 1. Transform Broadcasting
- **Camera TF Broadcaster**: Publishes static transforms from `OurCar/INS` to all camera frames
- **Frame Hierarchy**: `world → OurCar/INS → camera_frames`

### 2. Occupancy Mapping
- **Occupancy Mapping Node**: Processes depth camera data into 2D occupancy grids
- **OctoMap Integration**: Uses ROS OctoMap package for 3D mapping with 2D extraction
- **Dynamic Obstacle Tracking**: Tracks moving obstacles with velocity estimation

## Occupancy Mapping System

### **Input Data**
- **Depth Camera**: `/Unity_ROS_message_Rx/OurCar/Sensors/DepthCamera/image_raw` (16UC1, 640x480)
- **Camera Info**: `/Unity_ROS_message_Rx/OurCar/Sensors/DepthCamera/camera_info` (K matrix, distortion)
- **Vehicle Pose**: From Unity simulation via TF tree (`world → OurCar/INS`)

### **Output Topics**
- **Static Occupancy Grid**: `/perception/occupancy_grid` (nav_msgs/OccupancyGrid)
  - Buildings, barriers, road edges
  - Published at 5-10 Hz in `world` frame
- **Dynamic Obstacles**: `/perception/obstacles` (perception_msgs/ObstacleArray)
  - Moving vehicles, pedestrians with position + velocity
  - Published at 10-20 Hz with custom message format

### **Processing Pipeline**
1. **Depth Image → Point Cloud**: Convert depth pixels to 3D points using camera intrinsics
2. **Transform to World**: Apply TF transforms from camera frame to world coordinates
3. **OctoMap Update**: Insert 3D points into OctoMap for occupancy probability
4. **2D Extraction**: Extract 2D slice at configurable vehicle height
5. **Obstacle Detection**: Identify and track dynamic obstacles frame-to-frame
6. **Velocity Estimation**: Calculate obstacle velocities using simple differencing

### **Configuration Parameters**
```yaml
# perception/config/occupancy_mapping.yaml
mapping_range: 100.0          # Mapping radius in meters
cell_resolution: 0.2          # Grid cell size in meters
vehicle_height: 1.27          # Height for 2D extraction (0.0 = ground, 1.27 = CoM)
update_rate_static: 5.0       # Static map update frequency (Hz)
update_rate_dynamic: 15.0     # Dynamic obstacle update frequency (Hz)
min_obstacle_size: 0.5        # Minimum obstacle size to track (meters)
```

### **Coordinate Frames**
- **Input**: `OurCar/Sensors/DepthCamera` frame
- **Processing**: Transform to `world` frame via TF tree
- **Output**: Occupancy grid and obstacles in `world` coordinates

### **Message Definitions**
```cpp
// perception_msgs/Obstacle.msg
geometry_msgs/Point position      # World coordinates (x, y, z)
geometry_msgs/Vector3 velocity    # Velocity vector (vx, vy, vz)
float32 radius                    # Obstacle bounding radius

// perception_msgs/ObstacleArray.msg
Header header
Obstacle[] obstacles
```

### **Integration with Path Planning**
- **Frenet Frame Planning**: Occupancy grid provides static environment in world coordinates
- **Dynamic Collision Avoidance**: Obstacle velocities enable future collision prediction
- **Trajectory Generation**: Supports "Optimal Trajectory Generation for Dynamic Street Scenarios in a Frenet Frame"

## Coordinate Frames

```
world
└── OurCar/INS
    ├── rgb_camera_left   (0.82, -0.2, 0.0)
    ├── rgb_camera_right  (0.82,  0.2, 0.0)
    ├── depth_camera      (0.82,  0.0, 0.0)
    └── semantic_camera   (0.82,  0.0, 0.0)
```

## Usage

```bash
# Build and source workspace
catkin build
source devel/setup.bash

# Launch complete system (includes perception)
roslaunch system autonomous_system.launch

# Or launch perception separately
roslaunch perception perception.launch

# Start coordinate frame broadcaster manually
rosrun perception camera_tf_broadcaster

# Start occupancy mapping manually
rosrun perception occupancy_mapping_node
```

## Visualization

1. **RViz TF Display**:
   - Launch: `rviz`
   - Add → TF, set Fixed Frame to `world`

2. **Occupancy Grid**:
   - Add → Map, set Topic to `/perception/occupancy_grid`

3. **Dynamic Obstacles**:
   - Add → MarkerArray, set Topic to `/perception/obstacle_markers`







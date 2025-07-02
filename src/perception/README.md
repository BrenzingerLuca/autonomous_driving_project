# Perception Module

## Overview

The perception module provides coordinate frame transformations for the autonomous vehicle's sensor system. It establishes the spatial relationships between the world frame, vehicle INS, and camera sensors.

## Components

- **World-to-INS Broadcaster**: Transforms between world and vehicle INS coordinate frames
- **INS-to-Camera Broadcaster**: Defines camera positions relative to the vehicle INS

## Coordinate Frames

```
world
└── ins (OurCar/INS)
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
```

## Visualization

## Visualization

1. Launch RViz:  
  Terminal command: `rviz`

2. Add TF display:  
   Click **Add** in the bottom left corner  
   Select **TF**

3. Set Fixed Frame:  
   In the left panel, under **Global Options**, set **Fixed Frame** to `world`







# Perception Module

## Overview

The perception module provides step-by-step development of a complete 3D perception pipeline for the autonomous vehicle. We break down the complex task into manageable incremental steps, starting with camera projections and building up to full occupancy mapping.

## Development Roadmap

This module follows a progressive development approach:

### **Step 1: Camera Image Projection** 
- Project RGB camera feeds into depth camera coordinate frame
- Publish transformed RGB images aligned with depth data
- Verify camera intrinsics and coordinate transformations
- **Goal**: Synchronized RGB and depth data for further processing

### **Step 2: Basic Point Cloud Generation** 
- Use `depth_image_proc` to generate XYZ point clouds from depth data
- Publish standard `sensor_msgs/PointCloud2` messages
- **Goal**: Clean 3D point cloud visualization in RViz

### **Step 3: RGB Point Cloud Integration** 🚧 *Current Step*
- Combine RGB images with depth using `depth_image_proc`
- Generate colored RGBXYZ point clouds
- **Goal**: Full-color 3D point cloud for rich visualization

### **Step 4: OctoMap Integration**
- Process point clouds into OctoMap 3D occupancy representation
- Handle probabilistic occupancy updates
- **Goal**: 3D volumetric mapping of the environment

### **Step 5: 2D Occupancy Grid Extraction**
- Extract 2D slices from OctoMap at vehicle height
- Generate `nav_msgs/OccupancyGrid` for path planning
- **Goal**: 2D maps suitable for navigation algorithms

### **Step 6: Dynamic Obstacle Detection** *(Future)*
- Implement moving object detection and tracking
- Estimate obstacle velocities
- **Goal**: Complete perception system for dynamic environments

## Current Implementation: Step 1

### **Available Camera Feeds**
- **Left RGB Camera**: `/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraLeft/image_raw`
- **Right RGB Camera**: `/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraRight/image_raw`
- **Depth Camera**: `/Unity_ROS_message_Rx/OurCar/Sensors/DepthCamera/image_raw`
- **Camera Info**: `/Unity_ROS_message_Rx/OurCar/Sensors/DepthCamera/camera_info`

### **Target Outputs for Step 1**
- **Left RGB Projected**: `/perception/rgb_left_aligned` (projected to depth camera frame)
- **Right RGB Projected**: `/perception/rgb_right_aligned` (projected to depth camera frame)
- **Verification Topics**: For debugging projection accuracy

### **Camera Frame Transforms**
Current coordinate frame structure:
```
world
└── OurCar/INS
    ├── OurCar/Sensors/RGBCameraLeft   # 20cm left of sensor base
    ├── OurCar/Sensors/RGBCameraRight  # 20cm right of sensor base  
    └── OurCar/Sensors/DepthCamera     # Center of sensor base
```

**Sensor Base Position**: `(0.82, 0, 1.269)` meters from vehicle center
**Camera Separations**: 40cm baseline between left and right RGB cameras

### **Camera Intrinsics**
All cameras share similar intrinsic parameters (from Unity simulation):
```yaml
# Example from depth camera info
K: [240.0, 0.0, 320.0, 0.0, 240.0, 240.0, 0.0, 0.0, 1.0]  # 640x480 resolution
distortion_model: "plumb_bob"
D: [0.0, 0.0, 0.0, 0.0, 0.0]  # No distortion in simulation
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

# View camera transforms
rosrun tf view_frames
evince frames.pdf

# Visualize camera feeds
rosrun rqt_image_view rqt_image_view
```

## Development Tools

### **Image Visualization**
```bash
# View all camera feeds simultaneously
rosrun rqt_image_view rqt_image_view

# Monitor topic rates
rostopic hz /Unity_ROS_message_Rx/OurCar/Sensors/DepthCamera/image_raw
rostopic hz /Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraLeft/image_raw
```

### **Transform Debugging**
```bash
# Check TF tree
rosrun tf view_frames

# Monitor specific transforms
rosrun tf tf_echo world OurCar/Sensors/DepthCamera
rosrun tf tf_echo OurCar/Sensors/DepthCamera OurCar/Sensors/RGBCameraLeft
```

### **RViz Configuration**
1. **Camera Display**: Visualize camera feeds with pose information
2. **TF Display**: Show coordinate frame relationships  
3. **Image Display**: Compare original and projected images side-by-side

## Next Steps

Once Step 1 is complete:
1. Verify RGB-depth alignment accuracy
2. Measure projection timing performance  
3. Move to Step 2: Basic point cloud generation with `depth_image_proc`

## Files Structure

```
src/perception/
├── README.md                    # This file
├── CMakeLists.txt              # Build configuration
├── package.xml                 # ROS package dependencies
├── launch/
│   └── perception.launch       # Main launch file
├── src/
│   ├── camera_tf_broadcaster.cpp    # TF frame publisher
│   └── rgb_projection_node.cpp      # Step 1: Image projection (TODO)
├── config/
│   └── camera_projection.yaml       # Step 1 parameters (TODO)
└── msg/
    ├── Obstacle.msg            # Future: Dynamic obstacles
    └── ObstacleArray.msg       # Future: Obstacle collections
```







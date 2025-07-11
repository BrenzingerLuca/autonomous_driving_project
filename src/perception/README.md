## Development Tools

### saving octomap

```bash
# Save OctoMap
rosrun octomap_server octomap_saver -f src/perception/data/octomap.bt octomap_full:=/octomap_full

# Check saved OctoMap
octovis src/perception/data/octomap.bt
```

### saving the 2d octomap
How to safe the map?

- Open the Simulation with:
```bash
roslaunch system autonomous_system.launch
```

- Drive the full course (you can track the progress in rviz by selecting add / select by topic / map)


- Safe the map:
```bash
rosrun map_server map_saver -f src/perception/data/octomap_2d map:=/projected_map
```

### **Image Visualization**
```bash
# View all camera feeds simultaneously
rosrun rqt_image_view rqt_image_view

# Monitor topic rates
rostopic hz /Unity_ROS_message_Rx/OurCar/Sensors/DepthCamera/image_raw
rostopic hz /Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraLeft/image_raw
```

# Traffic light detector

The detector uses a ros yolo integration with darknet.

- Link to the repository: M. Bjelonic "YOLO ROS: Real-Time Object Detection for ROS", URL: https://github.com/leggedrobotics/darknet_ros, 2018.

-

# Perception Package Overview

## Nodes and Their Responsibilities

### 1. `camera_tf_broadcaster`
- **Function:** Publishes static transforms from the car's INS to all camera frames.
- **Topics published:** `/tf` (static transforms)
- **Topics received:** None

### 2. `rgb_projection_node`
- **Function:** Projects RGB images into 3D using camera parameters. Loads parameters from `config/camera_projection.yaml`.
- **Topics published:** (depends on config, typically point clouds or projected images)
- **Topics received:** Camera images, camera info

### 3. `traffic_light_detector.py` (YOLO Traffic Light & Car Detection Node)
- **Function:**
  - Detects cars and traffic lights in RGB images using a YOLOv8 model.
  - Estimates their 3D positions using depth images and camera intrinsics (from `/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraRight/camera_info`).
  - Tracks cars over time, estimates their speed and direction, and visualizes them in RViz (box and arrow markers).
  - Publishes traffic light status (color, position, pixel statistics).
  - Publishes annotated images and overlays for debugging.
- **Topics received:**
  - `/perception/rgb_right_aligned` (sensor_msgs/Image): RGB camera image
  - `/perception/depth_image_float` (sensor_msgs/Image): Depth image
  - `/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraRight/camera_info` (sensor_msgs/CameraInfo): Camera intrinsics
- **Topics published:**
  - `/yolo/traffic_lights/image` (sensor_msgs/Image): Annotated RGB image
  - `/yolo/npc_markers` (visualization_msgs/Marker): RViz markers for cars and traffic lights
  - `/yolo/car_positions` (std_msgs/Float32MultiArray): Car status (distance, confidence, position, speed)
  - `/yolo/traffic_light_status` (std_msgs/Float32MultiArray): Traffic light status (index, color, position, pixel stats)
  - `/yolo/rgb_depth_overlay` (sensor_msgs/Image): RGB+depth overlay for debugging

## General Functionality
- The perception pipeline synchronizes RGB and depth images, detects objects, estimates their 3D positions, and publishes visualization and status topics for downstream modules and RViz.
- Camera parameters (intrinsics, resolution, FOV) are dynamically updated from the CameraInfo topic for accurate 3D estimation.
- Car tracking uses a moving window and median filtering for robust speed/direction estimation and to reduce jitter in visualization.
- Only cars with significant movement (above a threshold) are visualized with direction arrows.
- Traffic light color is determined by pixel statistics in the detected region (HSV color space).

## Areas for Improvement
- **Parameterization:** Some thresholds (e.g., movement threshold for arrows, pixel count for traffic light color) are hardcoded and could be made configurable via ROS params.
- **Error Handling:** If CameraInfo is not received, fallback values are used, but a warning or error could be published.
- **Code Structure:** The code could be further modularized (e.g., separate car/traffic light logic into classes or files).
- **Testing:** More automated tests and simulation scenarios would help ensure robustness.
- **Performance:** For high frame rates, consider optimizing YOLO inference and marker publishing.
- **Documentation:** More inline comments and docstrings for each method would help future maintainers.

---

# Existing Instructions

### 1. `camera_tf_broadcaster`
- **Function:** Publishes static transforms from the car's INS to all camera frames.
- **Topics published:** `/tf` (static transforms)
- **Topics received:** None

### 2. `rgb_projection_node`
- **Function:** Projects RGB images into 3D using camera parameters. Loads parameters from `config/camera_projection.yaml`.
- **Topics published:** (depends on config, typically point clouds or projected images)
- **Topics received:** Camera images, camera info

### 3. `traffic_light_detector.py` (YOLO Traffic Light & Car Detection Node)
- **Function:**
  - Detects cars and traffic lights in RGB images using a YOLOv8 model.
  - Estimates their 3D positions using depth images and camera intrinsics (from `/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraRight/camera_info`).
  - Tracks cars over time, estimates their speed and direction, and visualizes them in RViz (box and arrow markers).
  - Publishes traffic light status (color, position, pixel statistics).
  - Publishes annotated images and overlays for debugging.
- **Topics received:**
  - `/perception/rgb_right_aligned` (sensor_msgs/Image): RGB camera image
  - `/perception/depth_image_float` (sensor_msgs/Image): Depth image
  - `/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraRight/camera_info` (sensor_msgs/CameraInfo): Camera intrinsics
- **Topics published:**
  - `/yolo/traffic_lights/image` (sensor_msgs/Image): Annotated RGB image
  - `/yolo/npc_markers` (visualization_msgs/Marker): RViz markers for cars and traffic lights
  - `/yolo/car_positions` (std_msgs/Float32MultiArray): Car status (distance, confidence, position, speed)
  - `/yolo/traffic_light_status` (std_msgs/Float32MultiArray): Traffic light status (index, color, position, pixel stats)
  - `/yolo/rgb_depth_overlay` (sensor_msgs/Image): RGB+depth overlay for debugging

## General Functionality
- The perception pipeline synchronizes RGB and depth images, detects objects, estimates their 3D positions, and publishes visualization and status topics for downstream modules and RViz.
- Camera parameters (intrinsics, resolution, FOV) are dynamically updated from the CameraInfo topic for accurate 3D estimation.
- Car tracking uses a moving window and median filtering for robust speed/direction estimation and to reduce jitter in visualization.
- Only cars with significant movement (above a threshold) are visualized with direction arrows.
- Traffic light color is determined by pixel statistics in the detected region (HSV color space).

## Areas for Improvement
- **Parameterization:** Some thresholds (e.g., movement threshold for arrows, pixel count for traffic light color) are hardcoded and could be made configurable via ROS params.
- **Error Handling:** If CameraInfo is not received, fallback values are used, but a warning or error could be published.
- **Code Structure:** The code could be further modularized (e.g., separate car/traffic light logic into classes or files).
- **Testing:** More automated tests and simulation scenarios would help ensure robustness.
- **Performance:** For high frame rates, consider optimizing YOLO inference and marker publishing.
- **Documentation:** More inline comments and docstrings for each method would help future maintainers.

---

````
# Perception Package README

---

This README provides a comprehensive overview of the `perception` package, its general functionality, and a detailed breakdown of its launch files and nodes.

## General Functionality

The `perception` package is a crucial component of the autonomous driving system, responsible for interpreting sensory information to understand the surrounding environment. Its primary functions include:

* **Object Detection**: Identifies and localizes key objects such as other vehicles and traffic lights using a YOLOv8 model.
* **3D Position Estimation**: Takes the 2D object detections and, by combining them with depth sensor data, calculates their real-world 3D positions.
* **State Estimation**: Determines the state of detected objects, such as the color of a traffic light or the velocity of another car.
* **Environment Mapping**: Integrates sensor data to build and maintain a 3D occupancy map of the environment for navigation and obstacle avoidance.
* **Data Visualization**: Publishes markers and transforms to RViz for debugging and real-time visualization of the perception system's output.

This package provides the foundational data for higher-level decision-making and motion planning modules.

---

## Launch Files

The main launch file, `perception.launch`, orchestrates the startup of all core nodes within the perception module.

### Arguments

The launch file can be configured with the following arguments:

* `enable_map` (default: `true`): If `true`, launches the `map_server` to provide a static 2D map.
* `enable_traffic_light_detector` (default: `true`): If `true`, launches the node to detect and estimate the state of traffic lights.
* `enable_car_position_estimator` (default: `true`): If `true`, launches the node to detect and track the 3D position of other cars.
* `object_detector_model_path` (default: `$(find perception)/data/models/best.pt`): Specifies the path to the YOLOv8 model file.

### Included Launch Files

* `camera_projection.launch`: Handles the projection of RGB camera data.
* `pointcloud.launch`: Manages the processing of depth images into point clouds.
* `octomap.launch`: Launches the OctoMap server for generating a 3D occupancy grid.

---

## Nodes

### `camera_tf_broadcaster`

A simple node that continuously broadcasts the static TF (transform) from the car's primary frame (`OurCar/INS`) to the camera sensor frames. This is essential for correctly placing sensor data within the car's coordinate system.

### `map_server`

When enabled, this standard ROS node loads and serves a pre-existing 2D map from a file. It also launches a `static_transform_publisher` to establish a fixed relationship between the map and world frames.

* **Published Topics:**
    * `/map_metadata`
    * `/map`
* **Published TFs:**
    * A static transform from `map` to `world`.

### `object_detector.py`

This node performs 2D object detection on an incoming image stream. It uses a YOLOv8 model to find objects of specified classes and publishes their bounding boxes.

* **Subscribed Topics:**
    * `/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraRight/image_raw` (`sensor_msgs/Image`): The raw image stream for detection.
* **Published Topics:**
    * `/perception/object_detector/detections` (`perception/BoundingBoxes`): A custom message containing the coordinates, class, and confidence for each detected object.
    * `/perception/object_detector/bbox_image` (`sensor_msgs/Image`): A debug image with the bounding boxes drawn on it.

### `car_position_estimator.py`

This node estimates the 3D position, velocity, and direction of detected cars. It synchronizes bounding box detections with depth images to perform this calculation and tracks cars over time.

* **Subscribed Topics:**
    * `/perception/object_detector/detections` (`perception/BoundingBoxes`): The 2D detections from the `object_detector` node.
    * `/perception/depth_image_float` (`sensor_msgs/Image`): The depth image corresponding to the detections.
    * `/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraRight/camera_info` (`sensor_msgs/CameraInfo`): Camera intrinsic parameters.
* **Published Topics:**
    * `/perception/car_position_detector/yolo/car_positions` (`std_msgs/Float32MultiArray`): An array containing the distance, confidence, 3D world coordinates, and speed for each tracked car.
    * `/perception/car_position_detector/car_markers` (`visualization_msgs/Marker`): Publishes cube markers for cars and arrow markers for their velocity for visualization in RViz.
* **Published TFs:**
    * Broadcasts a dynamic TF from `world` to `yolo_car_<id>` for each tracked car.

### `traffic_light_estimator.py`

This node is responsible for finding traffic lights, determining their 3D position, and identifying their current state (red or green).

* **Subscribed Topics:**
    * `/perception/object_detector/detections` (`perception/BoundingBoxes`): The 2D detections.
    * `/perception/depth_image_aligned` (`sensor_msgs/Image`): The depth image, aligned with the RGB camera.
    * `/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraRight/image_raw` (`sensor_msgs/Image`): The RGB image, used for color analysis of the traffic light.
    * `/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraRight/camera_info` (`sensor_msgs/CameraInfo`): Camera intrinsic parameters.
* **Published Topics:**
    * `/perception/traffic_light_estimator/traffic_light_status` (`std_msgs/Float32MultiArray`): An array containing detailed information for each detected light, including its status (red/green), position, and pixel counts for red/green colors.
    * `/perception/traffic_light_estimator/traffic_light_markers` (`visualization_msgs/Marker`): Publishes sphere markers in RViz at the traffic light's position, colored according to its detected state.

---

## Development Tools

### Saving OctoMap

```bash
# Save OctoMap
rosrun octomap_server octomap_saver -f src/perception/data/octomap.bt octomap_full:=/octomap_full

# Check saved OctoMap
octovis src/perception/data/octomap.bt
````

### Saving the 2D OctoMap

To save the 2D map:

  - Open the Simulation with:

<!-- end list -->

```bash
roslaunch system autonomous_system.launch
```

  - Drive the full course (you can track the progress in rviz by selecting add / select by topic / map)

  - Save the map:

<!-- end list -->

```bash
rosrun map_server map_saver -f src/perception/data/octomap_2d map:=/projected_map
```

### Image Visualization

```bash
# View all camera feeds simultaneously
rosrun rqt_image_view
```

```
```
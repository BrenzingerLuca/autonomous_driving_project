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

#### pointcloud.launch:

Converts raw depth sensor data into a usable 3D PointCloud2.

* **Subscribed Topics:**
    * `/Unity_ROS_message_Rx/OurCar/Sensors/DepthCamera/image_raw` (`sensor_msgs/Image`): The raw depth image from the simulation.
    * `/Unity_ROS_message_Rx/OurCar/Sensors/DepthCamera/camera_info` (`sensor_msgs/CameraInfo`): The intrinsic parameters of the depth camera.
* **Published Topics:**
    * `/perception/point_cloud_xyz` (`sensor_msgs/PointCloud2`): The resulting 3D point cloud of the environment.
    * `/perception/camera_info` (`sensor_msgs/CameraInfo`): A relayed version of the depth camera's info topic.
    
#### octomap.launch:

Launches the octomap_server to build a 3D occupancy map from incoming point cloud data. Because this is only needed to generate the map this nodelet is per default deactivated. You can activate it with the argument generate_octomap=:true.

* **Subscribed Topics:**
    * `/perception/point_cloud_xyz` (`sensor_msgs/PointCloud2`): The 3D point cloud used to build the map.
* **Published Topics:**
    * `/octomap_full` (`octomap_msgs/Octomap`): The complete 3D map in a binary format.
    * `/octomap_binary` (`octomap_msgs/Octomap`): A lighter version of the 3D map.
    * `/projected_map` (`nav_msgs/OccupancyGrid`): A 2D projection of the 3D map.

#### camera_projection.launch:

It first transforms the raw depth image into metric units (meters), then performs depth image registration by aligning the depth camera's view with the RGB camera's view. It transforms the depth image so each of its pixels corresponds to the same real-world point as the equivalent pixel in the RGB image. This is essential for accurately finding the 3D position of objects detected in the 2D color image.
 
* **Subscribed Topics:**
    * `/perception/depth_image_float` (`sensor_msgs/Image`): The depth image (in meters) that needs to be aligned.
    * `/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraRight/camera_info` (`sensor_msgs/CameraInfo`): The camera info of the target camera (the RGB camera).
    * `/Unity_ROS_message_Rx/OurCar/Sensors/DepthCamera/camera_info` (`sensor_msgs/CameraInfo`): The camera info of the source camera (the depth camera).
* **Published Topics:**
    * `/perception/depth_image_float` (`sensor_msgs/Image`): The depth image converted to float values (meters).
    * `/perception/depth_image_aligned` (`sensor_msgs/Image`): The newly generated depth image, perfectly aligned with the RGB camera's view.
    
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

#### Configuration Parameters

* `min_speed_threshold` (default: 1): Minimum speed threshold for car tracking
* `max_track_distance` (default: 2): Maximum distance for associating detections with existing tracks

* **Subscribed Topics:**
    * `/perception/object_detector/detections` (`perception/BoundingBoxes`): The 2D detections from the `object_detector` node.
    * `/perception/depth_image_float` (`sensor_msgs/Image`): The depth image corresponding to the detections.
    * `/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraRight/camera_info` (`sensor_msgs/CameraInfo`): Camera intrinsic parameters.
* **Published Topics:**
    * `/perception/car_position_detector/car_positions` (`perception/CarArray`): Structured array containing detailed information for each tracked car including ID, confidence, distance from ego car, lateral offset, global coordinates, speed, and direction vectors.
    * `/perception/car_position_detector/car_markers` (`visualization_msgs/Marker`): Publishes cube markers for cars and arrow markers for their velocity for visualization in RViz.

### `traffic_light_estimator.py`

This node is responsible for finding traffic lights, determining their 3D position, and identifying their current state (red or green). It analyzes the RGB values within detected traffic light bounding boxes to determine their color status.

* **Subscribed Topics:**
    * `/perception/object_detector/detections` (`perception/BoundingBoxes`): The 2D detections from the object_detector node.
    * `/perception/depth_image_aligned` (`sensor_msgs/Image`): The depth image, aligned with the RGB camera.
    * `/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraRight/image_raw` (`sensor_msgs/Image`): The RGB image, used for color analysis of the traffic light.
    * `/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraRight/camera_info` (`sensor_msgs/CameraInfo`): Camera intrinsic parameters.
* **Published Topics:**
    * `/perception/traffic_light_estimator/traffic_light_status` (`perception/TrafficLightArray`): Structured array containing detailed information for each detected traffic light, including ID, status (red/green), confidence, lateral offset percentage, pixel counts for red/green colors, global coordinates, and distance from ego car.
    * `/perception/traffic_light_estimator/traffic_light_markers` (`visualization_msgs/Marker`): Publishes sphere markers in RViz at the traffic light's position, colored according to its detected state (red or green).

---

## Development Tools

### Saving OctoMap

```bash
# Save OctoMap
rosrun octomap_server octomap_saver -f src/perception/data/octomap.bt octomap_full:=/octomap_full

# Check saved OctoMap
octovis src/perception/data/octomap.bt

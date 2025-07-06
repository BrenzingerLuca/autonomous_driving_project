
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
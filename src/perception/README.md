
## Development Tools

### saving octomap

```bash
# Save OctoMap
rosrun octomap_server octomap_saver -f src/perception/data/octomap.bt octomap_full:=/octomap_full

# Check saved OctoMap
octovis src/perception/data/octomap.bt
```


### **Image Visualization**
```bash
# View all camera feeds simultaneously
rosrun rqt_image_view rqt_image_view

# Monitor topic rates
rostopic hz /Unity_ROS_message_Rx/OurCar/Sensors/DepthCamera/image_raw
rostopic hz /Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraLeft/image_raw
```
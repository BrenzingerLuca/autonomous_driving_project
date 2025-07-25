# Team23_I2Ros_2025

## Third-Party Code Integration

This repository includes code from external sources that has been integrated directly (not as git submodules) for easier team collaboration:

### autoware_ai_messages
- **Source**: https://github.com/autowarefoundation/autoware_ai_messages.git
- **Purpose**: ROS message definitions for Autoware AI (ROS1 compatible)
- **Modifications**: 
  - Removed git history for easier integration
  - Added CATKIN_IGNORE files to unused packages (only autoware_msgs is built)
- **License**: Apache 2.0 (see src/autoware_ai_messages/LICENSE)

### frenet_optimal_planner  
- **Source**: https://github.com/SS47816/frenet_optimal_planner.git
- **Purpose**: Frenet coordinate-based trajectory planner for autonomous vehicles
- **Modifications**:
  - Removed git history for easier integration
  - Integrated with Team23 system via custom adapter (src/pathplanner/scripts/frenet_planner_adapter.py)
- **License**: MIT (see src/frenet_optimal_planner/LICENSE)

## Running the System

### Standard Ubuntu Simulation

For running the complete autonomous system with Unity simulation on Ubuntu:

```bash
# Build the workspace (first time only)
cd ~/team23_i2ros_2025
catkin build

# Source the workspace
source devel/setup.bash

# Launch the complete system
roslaunch system autonomous_system.launch
```

This will start all modules including perception, planning, control, and the Unity simulation.

### Windows Unity with WSL2 (Recommended for Performance)

If you're using WSL2 and want to run Unity on Windows for better performance:

1. **Check your setup:**
   ```bash
   ./scripts/check_unity_connectivity.sh
   ```

2. **Launch ROS in WSL2:**
   ```bash
   ./scripts/launch_with_windows_unity.sh
   ```

3. **Start Unity on Windows:**
   - Run `docs/WindowsBuild/Autonomous Driving Sim.exe`
   - Unity should automatically connect to ROS

For detailed setup instructions, see [src/simulation/README.md](src/simulation/README.md#wsl2--windows-unity-setup).

### Module Configuration

You can enable/disable specific modules:

```bash
# Disable controller (manual driving)
roslaunch system autonomous_system.launch enable_controller:=false

# Enable frenet planner instead of simple pathplanner
roslaunch system autonomous_system.launch enable_frenet_planner:=true

# Use Windows Unity
roslaunch system autonomous_system.launch windows_unity:=true
```

## Questions for Markus Ryll
- Is the DepthCamera raw value already distance? So it sees to 256m distance in 1m resolution?
- Do we know vehicle parameters like mass or max steering angle or max acceleration? Useful for control.
- Do we get points for achieving the tasks, or for achieving them the proper way? If we want to stop at the red light and hardcode the traffic light position instead of using the depth map, is this still full points?


## Next steps

### perception
- **HIGHEST PRIORITY:** create one large octomap of the full map without npcs as a static collision map. save it as described [here](src/perception/README.md). (done)
- process a 2d slice from octomap at ground height, so that it includes curbs. post the 2d map in every run.
- traffic light detection, [e.g. this with python](https://github.com/tunewriter/Traffic-Light-Detection) (in progress)
- create a rvviz config that nicely displays the octomap, 2d map and pointcloud info. save it to `/src/rviz.rviz`. (done)
- live point cloud change analysis to detect moving obstacles only. stream their 2d boundary box and velocity vector in world coords.
  - for every new point cloud:
    - remove points that are too high or too low to matter
    - compare point cloud with stored octomap and remove points that are in known static objects
    - the leftover points should be npc cars only
    - estimate a 2d bounding box
    - store the npc point cloud and 2d boundary box
  - by comparing current and previous npc pointclouds, we can maybe compare points between these frames and average their velocity.
- optional: stream npc acceleration too.
- optional: post static 3d octomap in every run for nicer looking rviz.
- optional: world coord point cloud logger? for use in sim, or only for main trajectory generation?
- optional: rgbxyz depth map

### controller 
- different controller (look [here for many example algos](https://github.com/AtsushiSakai/PythonRobotics?tab=readme-ov-file#path-tracking), e.g. [LQR](https://github.com/AtsushiSakai/PythonRobotics?tab=readme-ov-file#linearquadratic-regulator-lqr-speed-and-steering-control), have a look at the [trajectory message type](src/pathplanner/msg/FrenetTrajectory.msg) (a list of [target states](src/pathplanner/msg/TrajectoryPoint.msg)) for all parameters you can use) (leave the pid controller intact as fallback for the other members. add another controller node, add it's launch file, and modify the main controller launch file to use the new controller)
- optional: measure car parameters such as max acceleration or max steering angles from position logs. look [here](scripts/pose_analysis/pose_visualization.ipynb), but please use a new notebook.

### decision making
- hardcode traffic light positions
- if yellow or red traffic light is detected, find the nearest/correct traffic light from the hardcoded parameters. Post a 2d border vector that, when pathplanning overlays it on the static map, will block the road at the traffic light.
- optional: estimate if a yellow traffic light is still manageable

### pathplanner
- better master trajectory from perception's static octomap
- overlay traffic light blockades from decision making
- live obstacle avoidance according to [this paper](https://www.researchgate.net/publication/224156269_Optimal_Trajectory_Generation_for_Dynamic_Street_Scenarios_in_a_Frenet_Frame) and [this implementation](https://github.com/AtsushiSakai/PythonRobotics?tab=readme-ov-file#optimal-trajectory-in-a-frenet-frame)



---





## Quick Start

```bash
# Build the project
catkin build

# Start system
source devel/setup.bash
roslaunch system autonomous_system.launch
```

### System Arguments

| Argument | Default | Description |
|----------|---------|-------------|
| `enable_simulation` | `true` | Enable simulation module |
| `enable_perception` | `true` | Enable perception module |
| `enable_pose_logging` | `false` | Enable pose logging |
| `enable_trajectory_posting` | `true` | Enable trajectory posting |
| `enable_controller` | `false` | Enable controller module |
| `trajectory_file` | `pose_log_20250630_151815/smoothed.csv` | Path to trajectory file |

### Examples

```bash
# Run simulation with controller
roslaunch system autonomous_system.launch enable_controller:=true

# Run without simulation (hardware mode)
roslaunch system autonomous_system.launch enable_simulation:=false

# Enable pose logging with custom trajectory
roslaunch system autonomous_system.launch enable_pose_logging:=true trajectory_file:="$(rospack find system)/../../trajectories/custom_trajectory/my_trajectory.csv"
```

## Project Structure

```mermaid
stateDiagram-v2
  state "Simulation" as Simulation {
    Perception: Perception
    DecisionMaking: Decision Making
    PathPlanner: Path Planner
    Control: Control
    PoseLogger: Pose Logger

    Perception --> PathPlanner: 2d occupancy map, <br> obstacle velocities
    Perception --> DecisionMaking: 2d occupancy map, <br> obstacle velocities, <br> traffic light state, <br> distance
    PathPlanner --> Control: Trajectory
    DecisionMaking --> PathPlanner: blockade as a map overlay to stop at traffic light
  }

  state "External Analysis" as Analysis {
    PoseAnalysis: Pose log to default trajectory
  }

  csvlogs: CSV Logs
  PoseLogger --> csvlogs
```
*To preview Mermaid diagrams in VS Code, you may need the "Markdown Preview Mermaid Support" extension by Matt Bierner.*

```
src/
├── system/         # System launch orchestration
├── simulation/     # Unity-based simulation
├── perception/     # 3D perception pipeline (point clouds, depth processing)
├── pathplanner/    # Path planning and trajectory handling
├── controller/     # Vehicle control for following trajectory
└── dummy_controller/ # Reference controller (not used in launch)
```

![ROS Graph](docs/rosgraph.png)


## Cameras

To change camera resolution and FOV, edit [`simulation_config.json`](src/simulation/unity_sim/Build_Ubuntu/AD_Sim_Data/StreamingAssets/simulation_config.json).


#### RGB Cameras
- **Left RGB Camera**: `/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraLeft/image_raw`
- **Right RGB Camera**: `/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraRight/image_raw` (if configured)

#### Depth Camera
- **Image**: `/Unity_ROS_message_Rx/OurCar/Sensors/DepthCamera/image_raw`
- **Camera Info**: `/Unity_ROS_message_Rx/OurCar/Sensors/DepthCamera/camera_info`


#### Segmentation Camera
- **Image**: `/Unity_ROS_message_Rx/OurCar/Sensors/SemanticCamera/image_raw`


## Vehicle Control Parameters

#!!! link soirce file here
From the `VehicleControl.msg` and dummy controller analysis:

```cpp
// Control ranges
float32 Throttle    // -1.0 to 1.0 (torque applied to motors)
float32 Steering    // -1.0 to 1.0 (positive = turning right)
float32 Brake       //  0.0 to 1.0 (brake torque)
float32 Reserved    // Not used
```

**Control Frequency**: 100Hz (commands sent regardless of Unity simulator state)

## Setup

### Ubuntu Setup

- Use **Ubuntu 20.04** (last version compatible with ROS1 Noetic).
- If on windows, install it in wsl2.

#### WSL Installation (Windows)

WSL provides better performance than VirtualBox (approx. 10fps) and can integrate with VS Code.

1. Check available Linux distributions:
  ```bash
  wsl --list --online
  ```

2. Install Ubuntu 20.04:
  ```bash
  wsl --install -d Ubuntu-20.04
  ```
  
3. After installation completes, restart your PC.

4. Start Ubuntu by opening Windows Terminal and running:
  ```bash
  wsl
  ```

5. Update your system:
  ```bash
  sudo apt-get update
  sudo apt-get upgrade
  ```

6. Install Terminator (optional):
  ```bash
  sudo apt-get install terminator
  ```
  - Terminator can now be launched by pressing the windows key and searching "terminator".

7. VS Code Integration:
  - Install the WSL extension in your Windows VS Code
  - Press Ctrl+Shift+P and enter "wsl: connect to wsl using distro"
  - Select Ubuntu 20.04 from the list

### ROS Noetic Installation

1. Follow the official guide: [ROS Noetic Installation on Ubuntu](https://wiki.ros.org/noetic/Installation/Ubuntu)
    - Under **1.4 Installation**, choose **Desktop-Full Install** (recommended).
2. Add ROS setup to your shell:
    ```bash
    echo "source /opt/ros/noetic/setup.bash" >> ~/.bashrc
    source ~/.bashrc
    ```
3. Install catkin tools:
    ```bash
    sudo apt-get install python3-catkin-tools
    sudo apt-get install ros-noetic-octomap-ros ros-noetic-octomap-msgs ros-noetic-image-geometry ros-noetic-octomap-server ros-noetic-octomap-rviz-plugins
    ```

4. Fix rqt_graph dot saving issue:
    ```bash
    # Edit the ROS graph file to fix UTF-8 encoding issue
    sudo nano /opt/ros/noetic/lib/python3/dist-packages/rqt_graph/ros_graph.py
    
    # On line 414, change:
    # handle.write(self._current_dotcode)
    # to:
    # handle.write(self._current_dotcode.encode('utf-8'))
    ```
    **Note**: This fixes the "TypeError: a bytes-like object is required, not 'str'" error when saving dot files from rqt_graph.

## Sources

**perception**
- point cloud: [depth_image_proc](https://github.com/ros-perception/image_pipeline/tree/rolling/depth_image_proc/src), [gist example](https://gist.github.com/bhaskara/2400165)
- octomap: [octomap launch file](https://github.com/OctoMap/octomap_mapping/blob/master/octomap_server/launch/octomap_mapping.launch), [add imu transform](https://answers.ros.org/question/289736/)


# ROS Information
## Building and Running Projects

- Build your workspace:
  ```bash
  catkin build
  source devel/setup.bash
  ```
- Start the ROS master:
  ```bash
  roscore
  ```
- Run example nodes:
  - Subscriber: `rosrun tum_tutorial listener`
  - Publisher: `rosrun tum_tutorial talker`

## Useful ROS Commands

- Visualize nodes and topics: `rqt_graph`
- List topics: `rostopic list`
- Monitor topic rate (e.g., `/chatter`): `rostopic hz /chatter`
- List running nodes: `rosnode list`
- Node info (e.g., `talker`): `rosnode info talker`
- View raw image streams: `rosrun rqt_image_view rqt_image_view`
- View tf (transform) tree: `rosrun rqt_tf_tree rqt_tf_tree`


<!-- 
# Original README

## Getting started

To make it easy for you to get started with GitLab, here's a list of recommended next steps.

Already a pro? Just edit this README.md and make it your own. Want to make it easy? [Use the template at the bottom](#editing-this-readme)!

## Add your files

- [ ] [Create](https://docs.gitlab.com/ee/user/project/repository/web_editor.html#create-a-file) or [upload](https://docs.gitlab.com/ee/user/project/repository/web_editor.html#upload-a-file) files
- [ ] [Add files using the command line](https://docs.gitlab.com/topics/git/add_files/#add-files-to-a-git-repository) or push an existing Git repository with the following command:

```
cd existing_repo
git remote add origin https://gitlab.lrz.de/00000000014C1988/team23_i2ros_2025.git
git branch -M main
git push -uf origin main
```

## Integrate with your tools

- [ ] [Set up project integrations](https://gitlab.lrz.de/00000000014C1988/team23_i2ros_2025/-/settings/integrations)

## Collaborate with your team

- [ ] [Invite team members and collaborators](https://docs.gitlab.com/ee/user/project/members/)
- [ ] [Create a new merge request](https://docs.gitlab.com/ee/user/project/merge_requests/creating_merge_requests.html)
- [ ] [Automatically close issues from merge requests](https://docs.gitlab.com/ee/user/project/issues/managing_issues.html#closing-issues-automatically)
- [ ] [Enable merge request approvals](https://docs.gitlab.com/ee/user/project/merge_requests/approvals/)
- [ ] [Set auto-merge](https://docs.gitlab.com/user/project/merge_requests/auto_merge/)

## Test and Deploy

Use the built-in continuous integration in GitLab.

- [ ] [Get started with GitLab CI/CD](https://docs.gitlab.com/ee/ci/quick_start/)
- [ ] [Analyze your code for known vulnerabilities with Static Application Security Testing (SAST)](https://docs.gitlab.com/ee/user/application_security/sast/)
- [ ] [Deploy to Kubernetes, Amazon EC2, or Amazon ECS using Auto Deploy](https://docs.gitlab.com/ee/topics/autodevops/requirements.html)
- [ ] [Use pull-based deployments for improved Kubernetes management](https://docs.gitlab.com/ee/user/clusters/agent/)
- [ ] [Set up protected environments](https://docs.gitlab.com/ee/ci/environments/protected_environments.html)

***

# Editing this README

When you're ready to make this README your own, just edit this file and use the handy template below (or feel free to structure it however you want - this is just a starting point!). Thanks to [makeareadme.com](https://www.makeareadme.com/) for this template.

## Suggestions for a good README

Every project is different, so consider which of these sections apply to yours. The sections used in the template are suggestions for most open source projects. Also keep in mind that while a README can be too long and detailed, too long is better than too short. If you think your README is too long, consider utilizing another form of documentation rather than cutting out information.

## Name
Choose a self-explaining name for your project.

## Description
Let people know what your project can do specifically. Provide context and add a link to any reference visitors might be unfamiliar with. A list of Features or a Background subsection can also be added here. If there are alternatives to your project, this is a good place to list differentiating factors.

## Badges
On some READMEs, you may see small images that convey metadata, such as whether or not all the tests are passing for the project. You can use Shields to add some to your README. Many services also have instructions for adding a badge.

## Visuals
Depending on what you are making, it can be a good idea to include screenshots or even a video (you'll frequently see GIFs rather than actual videos). Tools like ttygif can help, but check out Asciinema for a more sophisticated method.

## Installation
Within a particular ecosystem, there may be a common way of installing things, such as using Yarn, NuGet, or Homebrew. However, consider the possibility that whoever is reading your README is a novice and would like more guidance. Listing specific steps helps remove ambiguity and gets people to using your project as quickly as possible. If it only runs in a specific context like a particular programming language version or operating system or has dependencies that have to be installed manually, also add a Requirements subsection.

## Usage
Use examples liberally, and show the expected output if you can. It's helpful to have inline the smallest example of usage that you can demonstrate, while providing links to more sophisticated examples if they are too long to reasonably include in the README.

## Support
Tell people where they can go to for help. It can be any combination of an issue tracker, a chat room, an email address, etc.

## Roadmap
If you have ideas for releases in the future, it is a good idea to list them in the README.

## Contributing
State if you are open to contributions and what your requirements are for accepting them.

For people who want to make changes to your project, it's helpful to have some documentation on how to get started. Perhaps there is a script that they should run or some environment variables that they need to set. Make these steps explicit. These instructions could also be useful to your future self.

You can also document commands to lint the code or run tests. These steps help to ensure high code quality and reduce the likelihood that the changes inadvertently break something. Having instructions for running tests is especially helpful if it requires external setup, such as starting a Selenium server for testing in a browser.

## Authors and acknowledgment
Show your appreciation to those who have contributed to the project.

## License
For open source projects, say how it is licensed.

## Project status
If you have run out of energy or time for your project, put a note at the top of the README saying that development has slowed down or stopped completely. Someone may choose to fork your project or volunteer to step in as a maintainer or owner, allowing your project to keep going. You can also make an explicit request for maintainers. -->

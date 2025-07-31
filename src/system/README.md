# System Module

Orchestrates the autonomous vehicle system by launching simulation, pathplanner, and controller modules.

## Usage

```bash
roslaunch system autonomous_system.launch
```

## System Arguments

| Argument                         | Default                                                        | Description                                                      |
|----------------------------------|----------------------------------------------------------------|------------------------------------------------------------------|
| `generate_octomap`               | `false`                                                        | Generate octomap from sensor data                                |
| `enable_simulation`              | `true`                                                         | Enable simulation module                                         |
| `enable_decisionmaker`           | `true`                                                         | Enable decision maker                                            |
| `enable_perception`              | `true`                                                         | Enable perception module (camera transforms and depth processing)|
| `enable_pose_logging`            | `false`                                                        | Enable pose logging                                              |
| `enable_path_posting`            | `true`                                                         | Enable path posting                                              |
| `enable_frenet_planner`          | `false`                                                        | Enable frenet optimal planner for trajectory planning            |
| `enable_dwa_planner`             | `false`                                                        | Enable DWA planner for trajectory planning                       |
| `enable_teb_planner`             | `true`                                                         | Enable TEB planner for trajectory planning                       |
| `enable_controller`              | `true`                                                         | Enable controller module                                         |
| `path_file`                      | `$(find pathplanner)` `/paths/octo_based/` `smoothed_v1.csv`   | Path to path file to use as fallback in case the trajectory planner lacks compute |
| `filter_distance`                | `0.1`                                                          | Minimum distance between path points (meters)                    |
| `enable_rviz`                    | `true`                                                         | Start RViz with default config                                   |
| `robot_model`                    | `$(find system)` `/urdf/ourcar.urdf`                           | Path to robot URDF model                                         |
| `enable_model_display`           | `true`                                                         | Enable robot model and TF publishing                             |
| `decisionmaker_output`           | `log`                                                          | Output type for decisionmaker nodes                              |
| `perception_output`              | `log`                                                          | Output type for perception nodes                                 |
| `pathplanner_output`             | `log`                                                          | Output type for pathplanner nodes                                |
| `controller_output`              | `log`                                                          | Output type for controller nodes                                 |
| `robot_state_publisher_output`   | `log`                                                          | Output type for robot_state_publisher                            |
| `rviz_output`                    | `log`                                                          | Output type for rviz                                             |

## Examples

```bash
# Run simulation with controller
roslaunch system autonomous_system.launch enable_controller:=true

# Run without simulation (hardware mode)
roslaunch system autonomous_system.launch enable_simulation:=false

# Enable pose logging with custom fallback path
roslaunch system autonomous_system.launch enable_pose_logging:=true path_file:="$(rospack find system)/../../trajectories/custom_trajectory/my_trajectory.csv"
```

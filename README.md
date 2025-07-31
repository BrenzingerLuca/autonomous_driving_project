# Team23_I2Ros_2025
## Running the system
### Installing Dependencies

```bash
./setup/setup_environment.sh
```
### Quick Start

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

### Further Inormation
Further Information about the single packages can be found in the README files of the according package source folders.
For example: The information and explanaition of the perception package can be found in ../src/perception/README.md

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


# System Module

Orchestrates the autonomous vehicle system by launching simulation, pathplanner, and controller modules.

## Usage

```bash
roslaunch system autonomous_system.launch
```

## Arguments

| Argument | Default | Description |
|----------|---------|-------------|
| `enable_simulation` | `true` | Enable simulation module |
| `enable_pose_logging` | `false` | Enable pose logging |
| `enable_trajectory_posting` | `true` | Enable trajectory posting |
| `enable_controller` | `true` | Enable controller module |
| `trajectory_file` | `pose_log_20250630_151815/smoothed.csv` | Path to trajectory file |

## Example

```bash
# Run without simulation
roslaunch system autonomous_system.launch enable_simulation:=false

# Use custom trajectory with pose logging
roslaunch system autonomous_system.launch enable_pose_logging:=true trajectory_file:="$(rospack find system)/../../trajectories/custom_trajectory/my_trajectory.csv"
```

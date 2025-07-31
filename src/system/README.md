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
| `enable_decisionmaker` | `true` | Enable decision maker |
| `enable_perception` | `true` | Enable perception module |
| `enable_pose_logging` | `false` | Enable pose logging |
| `enable_path_posting` | `true` | Enable path posting |
| `enable_frenet_planner` | `false` | Enable frenet optimal planner |
| `enable_dwa_planner` | `true` | Enable DWA planner |
| `enable_teb_planner` | `false` | Enable TEB planner |
| `enable_controller` | `true` | Enable controller module |
| `enable_rviz` | `true` | Start RViz with default config |
| `path_file` | `$(find pathplanner)/paths/octo_based/smoothed_v1.csv` | Path to path file |
e

```bash
# Run without simulation
roslaunch system autonomous_system.launch enable_simulation:=false

# Run with custom path file
roslaunch system autonomous_system.launch path_file:="/path/to/custom/trajectory.csv"
```

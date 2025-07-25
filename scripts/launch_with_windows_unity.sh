#!/bin/bash

# Script to launch the autonomous system with Windows Unity simulation
# 
# Prerequisites:
# 1. Windows Unity simulation should be running from the WindowsBuild folder
# 2. The Windows simulation config should point to the WSL2 IP address
#
# Usage: ./launch_with_windows_unity.sh [additional roslaunch args]

echo "=== Launching ROS Autonomous System with Windows Unity ==="
echo "Make sure to:"
echo "1. Start the Unity simulation on Windows first"
echo "2. Verify the simulation_config.json in WindowsBuild points to WSL IP: $(hostname -I | awk '{print $1}')"
echo ""

# Source the workspace
cd "$(dirname "$0")/.."
source devel/setup.bash

# Launch with windows_unity flag
echo "Launching autonomous system..."
roslaunch system autonomous_system.launch windows_unity:=true "$@"

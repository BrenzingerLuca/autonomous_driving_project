#!/bin/bash

# Script to check WSL2-Windows Unity connectivity setup
#
# This script verifies that your network configuration is correct
# for running Unity on Windows while ROS runs in WSL2

echo "=== WSL2-Windows Unity Connectivity Checker ==="
echo ""

# Get WSL2 IP
WSL_IP=$(hostname -I | awk '{print $1}')
echo "1. WSL2 IP Address: $WSL_IP"

# Check if simulation config exists and read it
CONFIG_FILE="/home/ros/team23_i2ros_2025/docs/WindowsBuild/Autonomous Driving Sim_Data/StreamingAssets/simulation_config.json"

if [ -f "$CONFIG_FILE" ]; then
    echo "2. Windows Unity config file found: ✓"
    
    # Extract addresses from config
    CONTROL_ADDR=$(grep -A 3 '"controlConfig"' "$CONFIG_FILE" | grep '"address"' | sed 's/.*: *"\([^"]*\)".*/\1/')
    SENSOR_ADDR=$(grep -A 10 '"sensorConfig"' "$CONFIG_FILE" | grep '"address"' | sed 's/.*: *"\([^"]*\)".*/\1/')
    
    echo "   Control config address: $CONTROL_ADDR"
    echo "   Sensor config address: $SENSOR_ADDR"
    
    if [ "$CONTROL_ADDR" = "$WSL_IP" ] && [ "$SENSOR_ADDR" = "$WSL_IP" ]; then
        echo "   Unity config addresses match WSL IP: ✓"
    else
        echo "   WARNING: Unity config addresses don't match WSL IP!"
        echo "   Expected: $WSL_IP"
        echo "   Found Control: $CONTROL_ADDR, Sensor: $SENSOR_ADDR"
        echo "   Please update the simulation_config.json file."
    fi
else
    echo "2. Windows Unity config file NOT found: ✗"
    echo "   Expected at: $CONFIG_FILE"
fi

echo ""
echo "3. Network interface check:"
ip route | grep default
echo ""

echo "4. Port availability check:"
# Check if ports are available
for port in 9998 6657; do
    if ss -tuln | grep -q ":$port "; then
        echo "   Port $port is in use (this is expected if ROS is running)"
    else
        echo "   Port $port is available"
    fi
done

echo ""
echo "=== Setup Instructions ==="
echo "1. Make sure the Unity config addresses above match your WSL IP"
echo "2. Start ROS with: ./scripts/launch_with_windows_unity.sh"
echo "3. Then start Unity on Windows: Autonomous Driving Sim.exe"
echo ""
echo "If connection fails, check Windows Firewall settings."

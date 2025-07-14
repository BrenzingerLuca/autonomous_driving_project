# Team23 I2ROS 2025 Setup Files

This directory contains all the setup files and scripts needed to configure the development environment for the autonomous vehicle project.

## Files

### Requirements Files
- `requirements.txt` - Python package dependencies
- `apt_dependencies.txt` - System packages (APT)
- `ros_dependencies.txt` - ROS Noetic packages

### Setup Scripts
- `setup_environment.sh` - Main setup script with error handling
- `README.md` - This documentation file

## Quick Start

From the project root directory, run:

```bash
# Make script executable
chmod +x setup/setup_environment.sh

# Run full setup
./setup/setup_environment.sh

# Or run specific parts
./setup/setup_environment.sh --ros-only      # Only ROS packages
./setup/setup_environment.sh --python-only  # Only Python packages
./setup/setup_environment.sh --no-conda     # Skip conda environment
./setup/setup_environment.sh --help         # Show help
```

## Manual Installation

If the automated script fails, you can install dependencies manually:

### 1. System Dependencies
```bash
sudo apt-get update
sudo apt-get upgrade -y

# Install from apt_dependencies.txt
while read package; do
    sudo apt-get install -y "$package"
done < setup/apt_dependencies.txt
```

### 2. ROS Noetic
```bash
# Add ROS repository
sudo sh -c 'echo "deb http://packages.ros.org/ros/ubuntu $(lsb_release -sc) main" > /etc/apt/sources.list.d/ros-latest.list'
curl -s https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | sudo apt-key add -
sudo apt-get update

# Install ROS packages
sudo apt-get install -y ros-noetic-desktop-full
sudo apt-get install -y python3-catkin-tools python3-rosdep

# Setup ROS environment
echo "source /opt/ros/noetic/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

### 3. Python Dependencies
```bash
# Update pip
python3 -m pip install --upgrade pip

# Install Python packages
pip3 install --user -r setup/requirements.txt
```

### 4. Build ROS Workspace
```bash
# From project root
catkin build
source devel/setup.bash
```
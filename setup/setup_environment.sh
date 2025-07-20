#!/bin/bash

# Team23 I2ROS 2025 Environment Setup Script (Improved)
# This script sets up the complete environment for the autonomous vehicle project
# with better error handling for package repository issues

set -e  # Exit on any error (disabled for package installs)

# Colors for output
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

# Function to print colored output
print_status() {
    echo -e "${GREEN}[INFO]${NC} $1"
}

print_warning() {
    echo -e "${YELLOW}[WARNING]${NC} $1"
}

print_error() {
    echo -e "${RED}[ERROR]${NC} $1"
}

# Check if running on Ubuntu 20.04
check_ubuntu_version() {
    if [[ $(lsb_release -rs) != "20.04" ]]; then
        print_error "This script is designed for Ubuntu 20.04. Current version: $(lsb_release -rs)"
        exit 1
    fi
    print_status "Ubuntu 20.04 detected ✓"
}

# Update system packages
update_system() {
    print_status "Updating system packages..."
    sudo apt-get update
    sudo apt-get upgrade -y
}

# Install APT dependencies with error handling
install_apt_dependencies() {
    print_status "Installing APT dependencies..."
    if [[ -f "setup/apt_dependencies.txt" ]]; then
        failed_packages=()
        while IFS= read -r package || [ -n "$package" ]; do
            # Skip comments and empty lines
            if [[ ! "$package" =~ ^[[:space:]]*# ]] && [[ -n "$package" ]]; then
                package=$(echo "$package" | xargs)  # Trim whitespace
                print_status "Installing $package..."
                
                if ! sudo apt-get install -y "$package"; then
                    print_warning "Failed to install $package"
                    failed_packages+=("$package")
                fi
            fi
        done < setup/apt_dependencies.txt
        
        if [[ ${#failed_packages[@]} -gt 0 ]]; then
            print_warning "Failed APT packages: ${failed_packages[*]}"
        fi
    else
        print_error "apt_dependencies.txt not found!"
        exit 1
    fi
}

# Install minimal ROS Noetic (more reliable)
install_ros_noetic() {
    print_status "Installing ROS Noetic..."
    
    # Add ROS repository
    sudo sh -c 'echo "deb http://packages.ros.org/ros/ubuntu $(lsb_release -sc) main" > /etc/apt/sources.list.d/ros-latest.list'
    
    # Add ROS keys (try multiple methods)
    if ! curl -s https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | sudo apt-key add -; then
        print_warning "Failed to add ROS key via curl, trying wget..."
        if ! wget -q -O - https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | sudo apt-key add -; then
            print_error "Failed to add ROS key"
            exit 1
        fi
    fi
    
    # Update package index with retries
    print_status "Updating package index..."
    for i in {1..3}; do
        if sudo apt-get update; then
            break
        else
            print_warning "Package update failed, retrying ($i/3)..."
            sleep 5
        fi
    done
    
    # Install ROS packages from ros_dependencies.txt
    print_status "Installing ROS packages from ros_dependencies.txt..."
    if [[ -f "setup/ros_dependencies.txt" ]]; then
        failed_ros_packages=()
        while IFS= read -r package || [ -n "$package" ]; do
            # Skip comments and empty lines
            if [[ ! "$package" =~ ^[[:space:]]*# ]] && [[ -n "$package" ]]; then
                package=$(echo "$package" | xargs)  # Trim whitespace
                print_status "Installing $package..."
                
                if ! sudo apt-get install -y "$package"; then
                    print_warning "Failed to install $package"
                    failed_ros_packages+=("$package")
                fi
            fi
        done < setup/ros_dependencies.txt
        
        if [[ ${#failed_ros_packages[@]} -gt 0 ]]; then
            print_warning "Failed ROS packages: ${failed_ros_packages[*]}"
            print_warning "You may need to install these manually later"
        fi
    else
        print_error "setup/ros_dependencies.txt not found!"
        exit 1
    fi
    
    # Initialize rosdep
    if [[ ! -f "/etc/ros/rosdep/sources.list.d/20-default.list" ]]; then
        print_status "Initializing rosdep..."
        sudo rosdep init
    fi
    rosdep update
    
    # Add ROS setup to bashrc
    if ! grep -q "source /opt/ros/noetic/setup.bash" ~/.bashrc; then
        echo "source /opt/ros/noetic/setup.bash" >> ~/.bashrc
        print_status "Added ROS setup to ~/.bashrc"
    fi
    
    # Add Python user scripts to PATH
    if ! grep -q "export PATH=\"\$HOME/.local/bin:\$PATH\"" ~/.bashrc; then
        echo "export PATH=\"\$HOME/.local/bin:\$PATH\"" >> ~/.bashrc
        print_status "Added Python user scripts to PATH in ~/.bashrc"
    fi
}

# Fix rqt_graph UTF-8 issue
fix_rqt_graph() {
    print_status "Fixing rqt_graph UTF-8 encoding issue..."
    
    RQT_GRAPH_FILE="/opt/ros/noetic/lib/python3/dist-packages/rqt_graph/ros_graph.py"
    
    if [[ -f "$RQT_GRAPH_FILE" ]]; then
        # Create backup
        sudo cp "$RQT_GRAPH_FILE" "${RQT_GRAPH_FILE}.backup"
        
        # Apply fix
        sudo sed -i 's/handle\.write(self\._current_dotcode)/handle.write(self._current_dotcode.encode('\''utf-8'\''))/g' "$RQT_GRAPH_FILE"
        
        print_status "rqt_graph UTF-8 fix applied"
    else
        print_warning "rqt_graph file not found, skipping fix"
    fi
}

# Update pip
update_pip() {
    print_status "Updating pip..."
    python3 -m pip install --upgrade pip
}

# Install Python dependencies with error handling
install_python_dependencies() {
    print_status "Installing Python dependencies..."
    
    if [[ -f "setup/requirements.txt" ]]; then
        # Install packages one by one to handle failures
        failed_python_packages=()
        while IFS= read -r package || [ -n "$package" ]; do
            # Skip comments and empty lines
            if [[ ! "$package" =~ ^[[:space:]]*# ]] && [[ -n "$package" ]]; then
                package=$(echo "$package" | xargs)  # Trim whitespace
                print_status "Installing Python package: $package"
                
                if ! pip3 install --user "$package"; then
                    print_warning "Failed to install Python package: $package"
                    failed_python_packages+=("$package")
                fi
            fi
        done < setup/requirements.txt
        
        if [[ ${#failed_python_packages[@]} -gt 0 ]]; then
            print_warning "Failed Python packages: ${failed_python_packages[*]}"
        fi
    else
        print_error "requirements.txt not found!"
        exit 1
    fi
}

# Check for required dependency files
check_dependency_files() {
    print_status "Checking for required dependency files..."
    
    local missing_files=()
    
    # Check for apt_dependencies.txt
    if [[ ! -f "setup/apt_dependencies.txt" ]]; then
        missing_files+=("setup/apt_dependencies.txt")
    fi
    
    # Check for ros_dependencies.txt
    if [[ ! -f "setup/ros_dependencies.txt" ]]; then
        missing_files+=("setup/ros_dependencies.txt")
    fi
    
    # Check for requirements.txt
    if [[ ! -f "setup/requirements.txt" ]]; then
        missing_files+=("setup/requirements.txt")
    fi
    
    if [[ ${#missing_files[@]} -gt 0 ]]; then
        print_error "Required dependency files are missing:"
        for file in "${missing_files[@]}"; do
            print_error "  - $file"
        done
        print_error ""
        print_error "Please create these files with the required dependencies before running this script."
        print_error "You can find examples in the project documentation or README.md"
        exit 1
    fi
    
    print_status "All dependency files found ✓"
}

# Test ROS installation
test_ros_installation() {
    print_status "Testing ROS installation..."
    
    # Source ROS
    source /opt/ros/noetic/setup.bash
    
    # Test basic ROS commands
    if command -v rosversion &> /dev/null; then
        print_status "ROS version: $(rosversion -d)"
    else
        print_warning "ROS commands not found in PATH"
    fi
    
    # Test catkin
    if command -v catkin &> /dev/null; then
        print_status "Catkin tools available"
    else
        print_warning "Catkin tools not found"
    fi
}

# Main setup function
main() {
    print_status "Starting Team23 I2ROS 2025 Environment Setup (Improved)..."
    print_status "================================================================"
    
    # Disable strict error checking for package installs
    set +e
    
    # Check system requirements
    check_ubuntu_version
    
    # Check for required dependency files
    check_dependency_files
    
    # System setup
    update_system
    install_apt_dependencies
    
    # ROS setup
    install_ros_noetic
    fix_rqt_graph
    
    # Python setup
    update_pip
    install_python_dependencies
    
    # Test installation
    test_ros_installation
    
    print_status "================================================================"
    print_status "Setup completed!"
    print_status "Please run 'source ~/.bashrc' or restart your terminal"
    print_status "This will add Python user scripts to PATH (jupyter, ipython, etc.)"
    print_status "Build the ROS workspace with: catkin build"
    print_status "Run with: roslaunch system autonomous_system.launch"
    print_status ""
    print_status "If you encountered package installation failures, you can:"
    print_status "1. Try running the script again"
    print_status "2. Install missing packages manually"
}

# Handle command line arguments
case "${1:-}" in
    "--help"|"-h")
        echo "Team23 I2ROS 2025 Environment Setup Script (Improved)"
        echo "Usage: $0 [OPTIONS]"
        echo "Options:"
        echo "  --help, -h     Show this help message"
        echo "  --ros-only     Only install ROS packages"
        echo "  --python-only  Only install Python packages"
        exit 0
        ;;
    "--ros-only")
        print_status "Installing ROS packages only..."
        check_ubuntu_version
        update_system
        install_ros_noetic
        fix_rqt_graph
        test_ros_installation
        exit 0
        ;;
    "--python-only")
        print_status "Installing Python packages only..."
        update_pip
        install_python_dependencies
        exit 0
        ;;
esac

# Run main setup
main

cmake_minimum_required(VERSION 2.8.3)
project(controller)

# Compiler flags for C++11
add_compile_options(-std=c++11)

# Find catkin and dependencies
find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  roscpp
  rospy
  std_msgs
  simulation
  pathplanner
)

add_message_files(
  FILES
  TargetSpeed.msg
)

generate_messages(
  DEPENDENCIES
  std_msgs
)

# Catkin package
catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS
    geometry_msgs
    roscpp
    rospy
    std_msgs
    simulation
    pathplanner
    message_generation
    message_runtime
)

# Include directories
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

# Build PID controller node
add_executable(pid_controller_node src/pid_controller_node.cpp src/pid_controller.cpp)
target_link_libraries(pid_controller_node ${catkin_LIBRARIES})
add_dependencies(pid_controller_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

# Install Python scripts
catkin_install_python(PROGRAMS
  scripts/stanley_controller_node.py
  scripts/target_pose_node.py
  scripts/trajectory_visualizer.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

# Install launch files
install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
  PATTERN ".svn" EXCLUDE
)

# Install config files
install(DIRECTORY config/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/config
  PATTERN ".svn" EXCLUDE
)

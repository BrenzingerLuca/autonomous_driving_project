cmake_minimum_required(VERSION 2.8.3)

# Set policy to use NEW behavior for project() VERSION
cmake_policy(SET CMP0048 NEW)

project(pathplanner VERSION 1.0.0)

# Compiler flags for C++11
include(CheckCXXCompilerFlag)
CHECK_CXX_COMPILER_FLAG("-std=c++11" COMPILER_SUPPORTS_CXX11)
CHECK_CXX_COMPILER_FLAG("-std=c++0x" COMPILER_SUPPORTS_CXX0X)

if(COMPILER_SUPPORTS_CXX11)
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++11")
elseif(COMPILER_SUPPORTS_CXX0X)
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++0x")
endif()

# Find catkin and dependencies
find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  nav_msgs
  roscpp
  rospy
  std_msgs
  message_generation
  roslib
  frenet_optimal_planner
  autoware_msgs
  tf2_ros
  tf2_geometry_msgs
  perception
)

# Message files
add_message_files(
  FILES
  FrenetTrajectory.msg
  TrajectoryPoint.msg
  PathPoint.msg
)

# Service files
add_service_files(
  FILES
  GetPath.srv
)

# Generate messages
generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
  nav_msgs
)

# Catkin package
catkin_package(
  CATKIN_DEPENDS
    geometry_msgs
    nav_msgs
    roscpp
    rospy
    std_msgs
    message_runtime
    roslib
    frenet_optimal_planner
    autoware_msgs
    tf2_ros
    tf2_geometry_msgs
    perception
)

# Include directories
include_directories(
  ${catkin_INCLUDE_DIRS}
)

# Build pose logger node
add_executable(pose_logger_node src/pose_logger_node.cpp)
target_link_libraries(pose_logger_node ${catkin_LIBRARIES})
add_dependencies(pose_logger_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

#Build Path msg converter node
add_executable(trajectory_to_path src/trajectory_to_path.cpp)
target_link_libraries(trajectory_to_path ${catkin_LIBRARIES})
add_dependencies(trajectory_to_path ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

#Build Trajectory saver node
add_executable(trajectory_saver_node src/trajectory_saver_node.cpp)
target_link_libraries(trajectory_saver_node ${catkin_LIBRARIES})
add_dependencies(trajectory_saver_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

# Install Python scripts
catkin_install_python(PROGRAMS
  scripts/path_loader.py
  scripts/planner_adapter.py
  scripts/waypoint_poster.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

# Install launch files
install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
  PATTERN ".svn" EXCLUDE
)

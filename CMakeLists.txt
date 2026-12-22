cmake_minimum_required(VERSION 3.16)
project(kuka_agilus_bridge VERSION 0.3.0 LANGUAGES C CXX)

# ---------------------------------------------------------------------------
# Build modes
#   colcon build                -> ROS 2 package (ament_cmake), node + GUI
#   cmake -S . -B build && ...  -> plain CMake, works without ROS 2
# ---------------------------------------------------------------------------

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Build type" FORCE)
endif()

if(NOT UNIX)
  message(FATAL_ERROR "Only Linux is supported for now (POSIX sockets).")
endif()

option(KUKA_BUILD_GUI  "Build the ImGui desktop application (app/)" ON)
option(KUKA_BUILD_SIM  "Build the robot simulator"                  ON)
option(KUKA_WITH_ROS2  "Build the ROS 2 interface if ROS 2 is found" ON)
option(BUILD_TESTING   "Build the tests"                            ON)

find_package(Threads REQUIRED)

# --- ROS 2 (optional) ------------------------------------------------------
set(KUKA_HAVE_ROS2 OFF)
if(KUKA_WITH_ROS2)
  find_package(ament_cmake QUIET)
  if(ament_cmake_FOUND)
    find_package(rclcpp REQUIRED)
    find_package(sensor_msgs REQUIRED)
    find_package(geometry_msgs REQUIRED)
    find_package(std_msgs REQUIRED)
    find_package(std_srvs REQUIRED)
    find_package(diagnostic_msgs REQUIRED)
    find_package(trajectory_msgs REQUIRED)
    set(KUKA_HAVE_ROS2 ON)
    message(STATUS "ROS 2 found ($ENV{ROS_DISTRO}) - building ROS 2 interface")
  else()
    message(STATUS "ROS 2 not found - building without ROS 2 (source /opt/ros/<distro>/setup.bash to enable)")
  endif()
endif()

# ROS 2 expects executables in lib/<package> so that `ros2 run` finds them.
if(KUKA_HAVE_ROS2)
  set(KUKA_INSTALL_BIN_DIR lib/${PROJECT_NAME})
else()
  set(KUKA_INSTALL_BIN_DIR bin)
endif()

if(BUILD_TESTING)
  enable_testing()
endif()

add_subdirectory(communication)
if(KUKA_BUILD_GUI)
  add_subdirectory(app)
endif()

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY kuka   DESTINATION share/${PROJECT_NAME})

if(KUKA_HAVE_ROS2)
  ament_package()
endif()

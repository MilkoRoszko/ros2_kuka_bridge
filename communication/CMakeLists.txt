# ---------------------------------------------------------------------------
# communication/ - everything that talks to the robot or to ROS 2
#
#   kuka_comm         core library: EKI/XML protocol, TCP, KukaClient (no ROS)
#   kuka_sim          robot simulator library (emulates the KRC side)
#   kuka_sim_robot    simulator executable
#   kuka_ros          ROS 2 interface (only if ROS 2 is found)
#   kuka_bridge_node  headless ROS 2 bridge (only if ROS 2 is found)
#   kuka_comm_tests   unit + integration tests
# ---------------------------------------------------------------------------

set(KUKA_WARNINGS -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wno-sign-conversion)

# --- core library ----------------------------------------------------------
add_library(kuka_comm STATIC
  src/xml.cpp
  src/messages.cpp
  src/kuka_math.cpp
  src/kinematics.cpp
  src/config.cpp
  src/tcp.cpp
  src/eki_channel.cpp
  src/kuka_client.cpp
  src/teleop.cpp
)
add_library(kuka_bridge::comm ALIAS kuka_comm)
target_include_directories(kuka_comm PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(kuka_comm PUBLIC Threads::Threads)
target_compile_options(kuka_comm PRIVATE ${KUKA_WARNINGS})
set_target_properties(kuka_comm PROPERTIES POSITION_INDEPENDENT_CODE ON)

# --- simulator -------------------------------------------------------------
if(KUKA_BUILD_SIM OR BUILD_TESTING)
  add_library(kuka_sim STATIC sim/robot_simulator.cpp)
  target_include_directories(kuka_sim PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/sim)
  target_link_libraries(kuka_sim PUBLIC kuka_comm)
  target_compile_options(kuka_sim PRIVATE ${KUKA_WARNINGS})
endif()

if(KUKA_BUILD_SIM)
  add_executable(kuka_sim_robot sim/sim_main.cpp)
  target_link_libraries(kuka_sim_robot PRIVATE kuka_sim)
  target_compile_options(kuka_sim_robot PRIVATE ${KUKA_WARNINGS})
  install(TARGETS kuka_sim_robot RUNTIME DESTINATION ${KUKA_INSTALL_BIN_DIR})
endif()

# --- ROS 2 -----------------------------------------------------------------
if(KUKA_HAVE_ROS2)
  add_library(kuka_ros STATIC ros2/src/kuka_bridge_node.cpp)
  target_include_directories(kuka_ros PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/ros2/include)
  # Modern ament style (ament_target_dependencies is deprecated since Lyrical)
  target_link_libraries(kuka_ros PUBLIC
    kuka_comm
    rclcpp::rclcpp
    ${sensor_msgs_TARGETS}
    ${geometry_msgs_TARGETS}
    ${std_msgs_TARGETS}
    ${std_srvs_TARGETS}
    ${diagnostic_msgs_TARGETS}
    ${trajectory_msgs_TARGETS}
  )
  target_compile_options(kuka_ros PRIVATE ${KUKA_WARNINGS})
  target_compile_definitions(kuka_ros PUBLIC KUKA_BRIDGE_WITH_ROS2=1)

  add_executable(kuka_bridge_node ros2/src/bridge_node_main.cpp)
  target_link_libraries(kuka_bridge_node PRIVATE kuka_ros)
  install(TARGETS kuka_bridge_node RUNTIME DESTINATION ${KUKA_INSTALL_BIN_DIR})
  install(DIRECTORY ros2/launch DESTINATION share/${PROJECT_NAME})
endif()

# --- tests -----------------------------------------------------------------
if(BUILD_TESTING)
  add_executable(kuka_comm_tests tests/test_main.cpp)
  target_link_libraries(kuka_comm_tests PRIVATE kuka_comm kuka_sim)
  target_compile_definitions(kuka_comm_tests PRIVATE
    KUKA_BRIDGE_SOURCE_CONFIG="${PROJECT_SOURCE_DIR}/config/kuka_bridge.yaml"
    KUKA_BRIDGE_SOURCE_URDF="${PROJECT_SOURCE_DIR}/config/urdf/kr6_r900_sixx.urdf")
  add_test(NAME kuka_comm_tests COMMAND kuka_comm_tests)
  set_tests_properties(kuka_comm_tests PROPERTIES TIMEOUT 120)
endif()

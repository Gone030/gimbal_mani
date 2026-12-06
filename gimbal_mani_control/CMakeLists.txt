cmake_minimum_required(VERSION 3.8)
project(gimbal_mani_control)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(gimbal_mani_interfaces REQUIRED)
find_package(OpenCV REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(trajectory_msgs REQUIRED)

add_library(arm_upper_core
  src/upper_layer/arm_kinematics.cpp
  src/upper_layer/target_projector.cpp
  src/upper_layer/target_lock.cpp
  src/upper_layer/grasp_planner.cpp
  src/upper_layer/trajectory_builder.cpp
  src/upper_layer/arm_debug.cpp
  src/upper_layer/tof_approach.cpp
  src/upper_layer/arm_auto_controller.cpp
  src/upper_layer/arm_param_loader.cpp
  src/upper_layer/arm_tf_lookup.cpp
  src/upper_layer/arm_debug_snapshot_builder.cpp
)
target_include_directories(arm_upper_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(arm_upper_core
  builtin_interfaces
  geometry_msgs
  gimbal_mani_interfaces
  rclcpp
  std_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
  trajectory_msgs
)

add_executable(arm_upper_layer_main
  src/upper_layer/arm_upper_layer_main.cpp
  src/upper_layer/arm_upper_layer_node.cpp
)
target_include_directories(arm_upper_layer_main PRIVATE include)
ament_target_dependencies(arm_upper_layer_main
  geometry_msgs
  gimbal_mani_interfaces
  rcl_interfaces
  rclcpp
  sensor_msgs
  std_msgs
  std_srvs
  tf2
  tf2_geometry_msgs
  tf2_ros
  trajectory_msgs
)
target_link_libraries(arm_upper_layer_main arm_upper_core)

add_executable(arm_joint_test_node src/upper_layer/arm_joint_test_node.cpp)
ament_target_dependencies(arm_joint_test_node rclcpp sensor_msgs std_msgs trajectory_msgs)

add_executable(gimbal_upper_layer_main src/upper_layer/gimbal_upper_layer_main.cpp)
ament_target_dependencies(gimbal_upper_layer_main
  geometry_msgs gimbal_mani_interfaces rclcpp sensor_msgs std_msgs std_srvs trajectory_msgs)

add_executable(vision_node src/upper_layer/vision_node.cpp)
ament_target_dependencies(vision_node
  builtin_interfaces cv_bridge gimbal_mani_interfaces rcl_interfaces rclcpp sensor_msgs std_msgs)
target_link_libraries(vision_node ${OpenCV_LIBS})

add_executable(teleop_node src/upper_layer/gimbal_teleop_node.cpp)
ament_target_dependencies(teleop_node gimbal_mani_interfaces rclcpp std_msgs)

add_executable(jt_command_bridge src/routing/jt_command_bridge.cpp)
ament_target_dependencies(jt_command_bridge rclcpp trajectory_msgs)

add_executable(jt_command_router src/routing/jt_command_router.cpp)
ament_target_dependencies(jt_command_router rclcpp std_msgs trajectory_msgs)

add_executable(joint_state_overlay src/routing/joint_state_overlay.cpp)
ament_target_dependencies(joint_state_overlay rclcpp sensor_msgs)

install(TARGETS arm_upper_core
  EXPORT arm_upper_core_targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS
  arm_upper_layer_main
  arm_joint_test_node
  gimbal_upper_layer_main
  vision_node
  teleop_node
  jt_command_bridge
  jt_command_router
  joint_state_overlay
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_export_dependencies(
  builtin_interfaces geometry_msgs gimbal_mani_interfaces rclcpp std_msgs
  tf2 tf2_geometry_msgs tf2_ros trajectory_msgs)
ament_export_targets(arm_upper_core_targets HAS_LIBRARY_TARGET)
ament_package()

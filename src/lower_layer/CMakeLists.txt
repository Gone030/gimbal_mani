add_library(lower_layer_nodes INTERFACE)

add_executable(jt_command_bridge jt_command_bridge.cpp)
ament_target_dependencies(jt_command_bridge rclcpp trajectory_msgs)

add_executable(jt_command_router jt_command_router.cpp)
ament_target_dependencies(jt_command_router rclcpp std_msgs trajectory_msgs)

add_executable(real_command_gateway real_command_gateway.cpp)
ament_target_dependencies(
  real_command_gateway
  rclcpp
  sensor_msgs
  std_msgs
  std_srvs
  trajectory_msgs
)

add_executable(joint_state_overlay joint_state_overlay.cpp)
ament_target_dependencies(joint_state_overlay rclcpp sensor_msgs)

install(TARGETS
  jt_command_bridge
  jt_command_router
  real_command_gateway
  joint_state_overlay
  DESTINATION lib/${PROJECT_NAME})

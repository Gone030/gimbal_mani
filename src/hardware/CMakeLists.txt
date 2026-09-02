add_library(gimbal_mani_sts3215_hardware SHARED
  sts3215_bus.cpp
  sts3215_hardware.cpp
)

target_include_directories(gimbal_mani_sts3215_hardware
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/../../include>
    $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(gimbal_mani_sts3215_hardware
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

install(
  TARGETS gimbal_mani_sts3215_hardware
  EXPORT gimbal_mani_sts3215_hardware_targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

cmake_minimum_required(VERSION 3.8)
project(gimbal_mani)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(OpenCV REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(urdf REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)

set(MSG_TARGET ${PROJECT_NAME}_interfaces)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TargetBearingRange.msg"
  "msg/GimbalManualCmd.msg"
  "msg/ArmAutoDebug.msg"
  DEPENDENCIES std_msgs geometry_msgs
)

rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")

add_subdirectory(src/lower_layer)
add_subdirectory(src/upper_layer)
add_subdirectory(src/hardware)

pluginlib_export_plugin_description_file(
  hardware_interface
  gimbal_mani_hardware.xml
)



install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY config rviz
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY urdf models
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY msg
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY docs
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_sts3215_conversion test/test_sts3215_conversion.cpp)
  target_include_directories(test_sts3215_conversion PRIVATE include)
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_export_dependencies(hardware_interface pluginlib rclcpp rclcpp_lifecycle)
ament_export_targets(gimbal_mani_sts3215_hardware_targets HAS_LIBRARY_TARGET)

ament_package()

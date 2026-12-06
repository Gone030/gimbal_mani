cmake_minimum_required(VERSION 3.8)
project(gimbal_mani_sts3215_hardware)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(control_msgs REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(trajectory_msgs REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/sts3215_bus.cpp
  src/sts3215_hardware.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}
  hardware_interface pluginlib rclcpp rclcpp_lifecycle std_msgs)

add_executable(real_command_gateway src/real_command_gateway.cpp)
ament_target_dependencies(real_command_gateway
  control_msgs rclcpp rclcpp_action sensor_msgs std_msgs std_srvs trajectory_msgs)

pluginlib_export_plugin_description_file(
  hardware_interface
  gimbal_mani_sts3215_hardware.xml
)

install(TARGETS ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}_targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS real_command_gateway
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch tools urdf
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS tools/sts3215/single_servo_test.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME single_servo_test
)

install(DIRECTORY include/
  DESTINATION include
)
install(PROGRAMS tools/sts3215/home_recovery.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME home_recovery
)
install(PROGRAMS scripts/startup_home.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME startup_home
)
install(FILES tools/sts3215/single_servo_test.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_gtest(test_sts3215_conversion test/test_sts3215_conversion.cpp)
  target_include_directories(test_sts3215_conversion PRIVATE include)
  ament_add_gtest(test_sts3215_lifecycle test/test_sts3215_lifecycle.cpp)
  target_link_libraries(test_sts3215_lifecycle ${PROJECT_NAME} util)
  ament_target_dependencies(test_sts3215_lifecycle hardware_interface rclcpp rclcpp_lifecycle)
  ament_add_pytest_test(test_home_recovery test/test_home_recovery.py TIMEOUT 20)
  ament_add_pytest_test(test_hold_limits test/test_hold_limits.py TIMEOUT 20)
  ament_add_pytest_test(test_gateway_safety test/test_gateway_safety.py TIMEOUT 20
    ENV "GATEWAY_EXECUTABLE=$<TARGET_FILE:real_command_gateway>"
        "ROS_DOMAIN_ID=174" "ROS_LOCALHOST_ONLY=1")
endif()

ament_export_dependencies(hardware_interface pluginlib rclcpp rclcpp_lifecycle std_msgs)
ament_export_targets(${PROJECT_NAME}_targets HAS_LIBRARY_TARGET)
ament_package()

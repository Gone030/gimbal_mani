cmake_minimum_required(VERSION 3.8)
project(gimbal_mani_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch ui urdf worlds
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/mirror_auto_home.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME mirror_auto_home
)

install(PROGRAMS scripts/arm_mirror_ui.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME arm_mirror_ui
)
install(PROGRAMS scripts/gazebo_camera_view.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME gazebo_camera_view
)
install(PROGRAMS scripts/real_pregrasp.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME real_pregrasp
)
install(PROGRAMS scripts/arm_mirror_measure.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME arm_mirror_measure
)
install(PROGRAMS scripts/arm_rotation_trial.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME arm_rotation_trial
)
install(FILES scripts/arm_feedback.py scripts/arm_rotation_profile.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_arm_rotation_profile test/test_arm_rotation_profile.py)
endif()

ament_package()

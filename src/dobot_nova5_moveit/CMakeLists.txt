cmake_minimum_required(VERSION 3.8)
project(dobot_nova5_moveit)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS dobot_nova5_moveit/teleoperation/controller.py
  DESTINATION lib/${PROJECT_NAME} RENAME xbox_teleop)
install(PROGRAMS dobot_nova5_moveit/teleoperation/feedback_node.py
  DESTINATION lib/${PROJECT_NAME} RENAME nova5_feedback)

install(DIRECTORY config launch web DESTINATION share/${PROJECT_NAME})
install(FILES LICENSE DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  foreach(test_name mapping feedback hardware gripper recording)
    ament_add_pytest_test(test_${test_name} test/test_${test_name}.py
      WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../.."
      APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR})
  endforeach()
endif()

ament_package()

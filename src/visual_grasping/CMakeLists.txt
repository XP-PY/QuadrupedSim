cmake_minimum_required(VERSION 3.8)
project(visual_grasping)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS visual_grasping/pick_place.py DESTINATION lib/${PROJECT_NAME} RENAME pick_place)
install(PROGRAMS visual_grasping/gripper_width.py DESTINATION lib/${PROJECT_NAME} RENAME gripper_width)
install(PROGRAMS visual_grasping/sensors/camera_node.py DESTINATION lib/${PROJECT_NAME} RENAME gemini305_camera)
install(PROGRAMS visual_grasping/interactive/task_manager.py DESTINATION lib/${PROJECT_NAME} RENAME task_manager)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
ament_package()

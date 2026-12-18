cmake_minimum_required(VERSION 3.8)
project(d1_max_slam)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS d1_max_slam/simulation.py DESTINATION lib/${PROJECT_NAME} RENAME simulation)
install(PROGRAMS d1_max_slam/lidar_fusion.py DESTINATION lib/${PROJECT_NAME} RENAME lidar_fusion)
install(PROGRAMS d1_max_slam/static_lidar_tf.py DESTINATION lib/${PROJECT_NAME} RENAME static_lidar_tf)
install(PROGRAMS d1_max_slam/algorithms/kiss/slam_node.py DESTINATION lib/${PROJECT_NAME} RENAME kiss_slam)
install(PROGRAMS d1_max_slam/algorithms/fast_lio/input_node.py DESTINATION lib/${PROJECT_NAME} RENAME fast_lio_input)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
ament_package()

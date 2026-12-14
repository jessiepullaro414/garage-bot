cmake_minimum_required(VERSION 3.8)
project(garage_buddy_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch meshes models urdf worlds DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/rover_pose scripts/rover_tour DESTINATION lib/${PROJECT_NAME})

ament_package()

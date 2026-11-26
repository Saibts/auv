cmake_minimum_required(VERSION 3.8)
project(open_frame_auv_stonefish)

find_package(ament_cmake REQUIRED)

install(DIRECTORY scenarios data launch rviz DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/thrust_allocator_stonefish.py DESTINATION lib/${PROJECT_NAME})

ament_package()

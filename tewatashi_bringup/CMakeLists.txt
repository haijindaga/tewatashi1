cmake_minimum_required(VERSION 3.22)
project(tewatashi_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config rviz DESTINATION share/${PROJECT_NAME})

ament_package()

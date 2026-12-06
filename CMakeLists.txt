cmake_minimum_required(VERSION 3.8)
project(d455_rtabmap)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()

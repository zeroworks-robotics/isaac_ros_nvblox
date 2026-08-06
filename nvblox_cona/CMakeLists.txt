cmake_minimum_required(VERSION 3.5)
project(nvblox_cona)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME})

ament_package()

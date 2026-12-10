cmake_minimum_required(VERSION 3.8)
project(ercmrv01_v2_sim)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch meshes urdf
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

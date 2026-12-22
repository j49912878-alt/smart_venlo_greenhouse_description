cmake_minimum_required(VERSION 3.8)
project(smart_venlo_greenhouse_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch meshes rviz urdf
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

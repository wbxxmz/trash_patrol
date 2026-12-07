cmake_minimum_required(VERSION 3.8)
project(trash_patrol_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  urdf
  worlds
  launch
  maps
  config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

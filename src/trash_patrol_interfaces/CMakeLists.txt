cmake_minimum_required(VERSION 3.8)
project(trash_patrol_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/NavState.msg"
  "msg/NavArrived.msg"
  "msg/ArmReady.msg"
  "msg/GraspResult.msg"
  "srv/NavGoto.srv"
  "srv/NavStatus.srv"
  DEPENDENCIES geometry_msgs builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()

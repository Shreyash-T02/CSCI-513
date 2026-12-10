cmake_minimum_required(VERSION 3.8)
project(coord_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CarState.msg"
  "msg/LockMsg.msg"
  "msg/AgentDiag.msg"
  "msg/DriveCmd.msg"
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()

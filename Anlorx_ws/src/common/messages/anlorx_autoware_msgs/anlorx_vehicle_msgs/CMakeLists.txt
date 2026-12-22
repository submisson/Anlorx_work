cmake_minimum_required(VERSION 3.8)
project(anlorx_vehicle_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/AnlorxWheelStatus.msg"
  "msg/AnlorxFourWheelStatus.msg"
  "msg/AnlorxForkStatus.msg"
  "msg/AnlorxPalletMask.msg"
  DEPENDENCIES builtin_interfaces std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()

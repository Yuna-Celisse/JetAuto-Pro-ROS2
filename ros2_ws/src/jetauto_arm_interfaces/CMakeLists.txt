cmake_minimum_required(VERSION 3.8)
project(jetauto_arm_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ArmState.msg"
  "msg/ArmFrame.msg"
  "srv/GetArmState.srv"
  "srv/MoveArm.srv"
  "srv/JogArm.srv"
  "action/ExecuteTrajectory.action"
  DEPENDENCIES builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()

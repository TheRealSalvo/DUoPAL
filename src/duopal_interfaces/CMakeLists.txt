cmake_minimum_required(VERSION 3.8)
project(duopal_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CartesianGoal.msg"
  "msg/ArmControllerState.msg"
  "msg/PanelMonitorState.msg"
  "msg/TrackedAgent.msg"
  "msg/TrackedAgents.msg"
  "msg/TrafficFlags.msg"
  "action/Yield.action"
  "action/KeepRight.action"
  "action/BackOff.action"
  "action/Approach.action"
  "action/Grasp.action"
  "action/Transport.action"
  "action/Place.action"
  "msg/MissionState.msg"
  "srv/Detect.srv"
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()

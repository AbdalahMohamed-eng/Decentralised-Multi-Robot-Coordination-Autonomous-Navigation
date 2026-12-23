cmake_minimum_required(VERSION 3.8)
project(langrobot_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LeaderState.msg"
  "msg/FollowerState.msg"
  "msg/SafetyStatus.msg"
  "msg/LeaderTrajectory.msg"
  "msg/FormationStatus.msg"
  "msg/FormationAssignment.msg"
  "msg/FormationPlan.msg"
  "srv/SetFormation.srv"
  "srv/ConfigureFormation.srv"
  DEPENDENCIES std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()

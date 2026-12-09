cmake_minimum_required(VERSION 3.8)
project(orthoalign_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Pose6D.msg"
  "msg/OrthoError.msg"
  "msg/Plan6D.msg"
  "srv/CheckPlan.srv"
  "srv/Decision.srv"
  "action/Align.action"
  DEPENDENCIES std_msgs
)
ament_package()

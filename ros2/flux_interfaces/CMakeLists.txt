cmake_minimum_required(VERSION 3.8)
project(flux_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Seam.msg" "msg/SeamArray.msg" "msg/WeldStep.msg" "msg/WeldPlan.msg" "msg/JobState.msg"
  "srv/PlanWelds.srv"
  "action/WeldJob.action"
  DEPENDENCIES geometry_msgs builtin_interfaces std_msgs)
ament_package()

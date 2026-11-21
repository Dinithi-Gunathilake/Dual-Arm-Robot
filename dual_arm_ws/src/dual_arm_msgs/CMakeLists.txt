cmake_minimum_required(VERSION 3.22)
project(dual_arm_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

# Phase 1: no custom messages yet.
# Phase 2+ will add:
#   msg/SwarmPose.msg
#   msg/TaskAssignment.msg
#   msg/HandoffEvent.msg
#   action/TrackTarget.action
#
# rosidl_generate_interfaces(${PROJECT_NAME}
#   "msg/SwarmPose.msg"
#   "msg/TaskAssignment.msg"
#   "msg/HandoffEvent.msg"
#   "action/TrackTarget.action"
#   DEPENDENCIES std_msgs geometry_msgs builtin_interfaces
# )

ament_package()


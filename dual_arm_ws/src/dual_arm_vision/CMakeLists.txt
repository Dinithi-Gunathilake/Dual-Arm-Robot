cmake_minimum_required(VERSION 3.22)
project(dual_arm_vision)

# Strict C++11 for performance-critical vision/tracking nodes
set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O3)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(dual_arm_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d aruco)

add_library(vision_pipeline_component SHARED
  src/vision_pipeline_node.cpp
)
target_include_directories(vision_pipeline_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(vision_pipeline_component
  ${OpenCV_LIBRARIES}
)
ament_target_dependencies(vision_pipeline_component
  rclcpp
  rclcpp_components
  sensor_msgs
  geometry_msgs
  std_msgs
  cv_bridge
  image_transport
  dual_arm_msgs
)
rclcpp_components_register_node(vision_pipeline_component
  PLUGIN "dual_arm_vision::VisionPipelineNode"
  EXECUTABLE vision_pipeline_node
)

add_library(swarm_tracker_component SHARED
  src/swarm_tracker_node.cpp
)
target_include_directories(swarm_tracker_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(swarm_tracker_component
  rclcpp
  rclcpp_components
  geometry_msgs
  std_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  dual_arm_msgs
)
rclcpp_components_register_node(swarm_tracker_component
  PLUGIN "dual_arm_vision::SwarmTrackerNode"
  EXECUTABLE swarm_tracker_node
)

install(TARGETS
  vision_pipeline_component
  swarm_tracker_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS
  vision_pipeline_node
  swarm_tracker_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()


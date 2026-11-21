cmake_minimum_required(VERSION 3.22)
project(dual_arm_description)

find_package(ament_cmake REQUIRED)
find_package(xacro REQUIRED)

# Install URDF/xacro files
install(DIRECTORY urdf/
  DESTINATION share/${PROJECT_NAME}/urdf
)

# Install controller configuration
install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

ament_package()


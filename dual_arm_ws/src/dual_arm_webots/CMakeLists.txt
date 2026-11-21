cmake_minimum_required(VERSION 3.22)
project(dual_arm_webots)

find_package(ament_cmake REQUIRED)

# Install Webots world files
install(DIRECTORY worlds/
  DESTINATION share/${PROJECT_NAME}/worlds
)

# Install PROTO files
install(DIRECTORY protos/
  DESTINATION share/${PROJECT_NAME}/protos
)

# Install driver configs
install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

# Install resource marker (required by ROS 2 ament index)
install(FILES resource/${PROJECT_NAME}
  DESTINATION share/ament_index/resource_index/packages
)

ament_package()


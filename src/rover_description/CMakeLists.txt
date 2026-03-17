cmake_minimum_required(VERSION 3.8)
project(rover_description)

find_package(ament_cmake REQUIRED)

# Install all package directories so launch files,
# URDF, meshes and RViz configs are accessible at runtime
# via get_package_share_directory("rover_description")
install(
  DIRECTORY urdf meshes launch rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
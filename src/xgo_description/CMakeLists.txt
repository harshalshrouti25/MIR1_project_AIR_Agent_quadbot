cmake_minimum_required(VERSION 3.8)
project(xgo_description)

find_package(ament_cmake REQUIRED)

# Install URDF/xacro, meshes (currently empty - boxes/cylinders only),
# and launch files so ros2 launch can locate them via the share directory.
install(DIRECTORY
  urdf
  meshes
  launch
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()

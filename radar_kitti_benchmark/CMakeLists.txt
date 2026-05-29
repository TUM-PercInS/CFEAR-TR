cmake_minimum_required(VERSION 3.14.4)
project(kitti-odom-eval)
find_package(ament_cmake_ros REQUIRED)

install(DIRECTORY
  python
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
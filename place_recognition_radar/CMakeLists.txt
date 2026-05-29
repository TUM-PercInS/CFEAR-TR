cmake_minimum_required(VERSION 3.14.4)
project(place_recognition_radar)

set (CMAKE_CXX_STANDARD 17)
set(CMAKE_BUILD_TYPE RelWithDebInfo)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(PYBIND11_PYTHON_VERSION 3.8 CACHE STRING "")
find_package(pybind11 REQUIRED)

find_package(PCL 1.7 REQUIRED)
find_package(OpenCV 4 REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(image_transport REQUIRED)
find_package(cfear_radarodometry REQUIRED)
find_package(alignment_checker REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(Boost REQUIRED COMPONENTS filesystem)

include(../cmake/CompilerOptions.cmake)

## Declare a C++ library
add_library(${PROJECT_NAME}
  src/${PROJECT_NAME}/Scancontext.cpp
  src/${PROJECT_NAME}/RadarScancontext.cpp
  src/${PROJECT_NAME}/EvaluationManager.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
)
target_link_libraries(${PROJECT_NAME} PUBLIC
  alignment_checker::alignment_checker
  cfear_radarodometry::cfear_radarodometry
  Boost::filesystem
  tf2_eigen::tf2_eigen
  ${OpenCV_LIBS}
  ${pcl_ros_TARGETS}
)

install(TARGETS 
  ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)
install(DIRECTORY
  python
  DESTINATION share/${PROJECT_NAME}/
)

ament_export_include_directories("include/${PROJECT_NAME}")
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(
  rclcpp
  tf2
  nav_msgs
  image_transport
  cfear_radarodometry
  alignment_checker
  pcl_ros
  Boost
)
ament_export_targets(${PROJECT_NAME})

set_global_target_properties(${PROJECT_NAME})

ament_package()
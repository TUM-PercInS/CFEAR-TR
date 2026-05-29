cmake_minimum_required(VERSION 3.14.4)
project(tbv_slam)
set (CMAKE_CXX_STANDARD 17)
set(CMAKE_BUILD_TYPE RelWithDebInfo)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -fvisibility=hidden")
set(PYBIND11_PYTHON_VERSION 3.8 CACHE STRING "")
find_package(pybind11 REQUIRED)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(laser_geometry REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(cfear_radarodometry REQUIRED)
find_package(place_recognition_radar REQUIRED)
find_package(alignment_checker REQUIRED)

find_package(OpenMP REQUIRED)
if(OPENMP_FOUND)
  set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${OpenMP_C_FLAGS} -O3")
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS} -O3")
  set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} ${OpenMP_EXE_LINKER_FLAGS}")
endif()

find_package(Ceres REQUIRED)
find_package(PCL 1.7 REQUIRED)
find_package(Eigen3 REQUIRED COMPONENTS)
find_package(Boost REQUIRED COMPONENTS filesystem program_options serialization)

include(../cmake/CompilerOptions.cmake)

set (${PROJECT_NAME}_LIB_SRCS
  src/${PROJECT_NAME}/loopclosure.cpp
  src/${PROJECT_NAME}/ceresoptimizer.cpp
  src/${PROJECT_NAME}/posegraph.cpp
  src/${PROJECT_NAME}/localization_visualizer.cpp
  src/${PROJECT_NAME}/localization_evaluation.cpp
  src/${PROJECT_NAME}/tbv_slam.cpp
  src/${PROJECT_NAME}/utils.cpp
)

add_library(${PROJECT_NAME} ${${PROJECT_NAME}_LIB_SRCS})
target_include_directories(${PROJECT_NAME} PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
)
target_link_libraries(${PROJECT_NAME} PUBLIC
  rclcpp::rclcpp
  tf2::tf2
  tf2_ros::tf2_ros
  tf2_geometry_msgs::tf2_geometry_msgs
  cfear_radarodometry::cfear_radarodometry
  place_recognition_radar::place_recognition_radar
  alignment_checker::alignment_checker
  Boost::serialization
  pybind11::embed
  ${sensor_msgs_TARGETS}
  ${pcl_ros_TARGETS}
)

add_executable(tbv_slam_online src/tbv_slam_online.cpp)
target_include_directories(tbv_slam_online PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
)
target_link_libraries(tbv_slam_online
  ${PROJECT_NAME}
  Boost::program_options
)

add_executable(topometric_localization src/topometric_localization.cpp)
target_include_directories(topometric_localization PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
)
target_link_libraries(topometric_localization
  ${PROJECT_NAME}
  Boost::program_options
)

install(TARGETS 
  ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS
  tbv_slam_online
  topometric_localization
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)
install(DIRECTORY
  model_parameters
  config
  DESTINATION share/${PROJECT_NAME}/
)

ament_export_include_directories("include/${PROJECT_NAME}")
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(
  rclcpp
  tf2
  tf2_ros
  tf2_geometry_msgs
  cfear_radarodometry
  place_recognition_radar
  alignment_checker
  Boost
  pybind11
)
ament_export_targets(${PROJECT_NAME})

set_global_target_properties(${PROJECT_NAME})
set_global_target_properties(tbv_slam_online)
set_global_target_properties(topometric_localization)

ament_package()
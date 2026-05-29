cmake_minimum_required(VERSION 3.14.4)
project(cfear_radarodometry)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++17")
set(CMAKE_BUILD_TYPE RelWithDebInfo)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(angles REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage REQUIRED)

find_package(Boost REQUIRED COMPONENTS program_options serialization filesystem)
find_package(Ceres REQUIRED)
find_package(OpenMP REQUIRED)
find_package(tsl-robin-map REQUIRED)

if(OPENMP_FOUND)
  set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${OpenMP_C_FLAGS} -O3 ")
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS} -O3")
  set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} ${OpenMP_EXE_LINKER_FLAGS}")
endif()

include(../cmake/CompilerOptions.cmake)

set (${PROJECT_NAME}_LIB_SRCS
  src/${PROJECT_NAME}/utils.cpp
  src/${PROJECT_NAME}/pointnormal.cpp
  src/${PROJECT_NAME}/registration.cpp
  src/${PROJECT_NAME}/n_scan_normal.cpp
  src/${PROJECT_NAME}/radar_filters.cpp
  src/${PROJECT_NAME}/odometrykeyframefuser.cpp
  src/${PROJECT_NAME}/radar_driver.cpp
  src/${PROJECT_NAME}/eval_trajectory.cpp #
  src/${PROJECT_NAME}/statistics.cpp # used to measure execution time
  src/${PROJECT_NAME}/types.cpp
  src/${PROJECT_NAME}/data_io.cpp
  src/${PROJECT_NAME}/other/voxel_hash_map.cpp
)

add_library(${PROJECT_NAME} ${${PROJECT_NAME}_LIB_SRCS})
target_include_directories(${PROJECT_NAME} PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
)
target_link_libraries(${PROJECT_NAME} PUBLIC
  rclcpp::rclcpp
  message_filters::message_filters
  tf2::tf2
  tf2_ros::tf2_ros
  tf2_eigen::tf2_eigen
  cv_bridge::cv_bridge
  image_transport::image_transport
  angles::angles
  rosbag2_cpp::rosbag2_cpp
  rosbag2_storage::rosbag2_storage
  Boost::serialization
  Boost::filesystem
  Ceres::ceres
  tsl::robin_map
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${visualization_msgs_TARGETS}
  ${pcl_ros_TARGETS}
  ${pcl_conversions_TARGETS}
  ${cv_bridge_TARGETS}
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

ament_export_include_directories("include/${PROJECT_NAME}")
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(
  rclcpp
  message_filters
  tf2
  tf2_ros
  tf2_eigen
  cv_bridge
  image_transport
  angles
  rosbag2_cpp
  rosbag2_storage
  Boost
  Ceres
  nav_msgs
  sensor_msgs
  geometry_msgs
  visualization_msgs
  pcl_ros
  pcl_conversions
  tsl-robin-map
)
ament_export_targets(${PROJECT_NAME})

set_global_target_properties(${PROJECT_NAME})

ament_package()
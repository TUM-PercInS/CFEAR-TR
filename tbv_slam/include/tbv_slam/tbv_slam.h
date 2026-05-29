#pragma once
#include <rclcpp/rclcpp.hpp>


#include <pcl_conversions/pcl_conversions.h>
#include "pcl/point_cloud.h"
#include <Eigen/Eigen>
#include <tf2_eigen/tf2_eigen.hpp>

#include "sensor_msgs/msg/point_cloud2.hpp"
#include "pcl/io/pcd_io.h"

#include <fstream>
#include "message_filters/subscriber.h"
#include "tf2_ros/message_filter.h"
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <geometry_msgs/msg/pose_stamped.hpp>

#include "pcl_conversions/pcl_conversions.h"

#include <time.h>
#include <fstream>
#include <cstdio>
#include "algorithm"
#include "map"

#include <pcl/common/transforms.h>
#include "tbv_slam/posegraph.h"
#include "cfear_radarodometry/types.h"

#include "tbv_slam/loopclosure.h"

namespace tbv_slam {

class TBVSLAM
{
  public:
  struct Parameters{

    loopclosure::BaseParameters loop_pars;

    const std::string ToString() const {
      std::ostringstream stringStream;
      stringStream << loop_pars.ToString();
      return stringStream.str();
    }
  };


  TBVSLAM( PoseGraphPtr graph, const TBVSLAM::Parameters& par = TBVSLAM::Parameters(), const rclcpp::Node::SharedPtr nh = nullptr, const bool load_parameters_from_ros = false );

  bool ProcessFrame(const bool optimize = true, const bool loopclosure = true); // No Multithreading

  bool FinishedLoopClosures(); // if false, there are unprocessed loop closures

protected:

  const TBVSLAM::Parameters& par_;
  PoseGraphPtr graph_;
  std::vector<std::shared_ptr<loopclosure>> loop_closures_;
  const rclcpp::Node::SharedPtr nh_;
};

}

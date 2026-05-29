#pragma once

#include "rclcpp/rclcpp.hpp"
#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
//#include "pcl_ros/point_cloud.h"

#include "stdio.h"
#include "cfear_radarodometry/types.h"
#include "tbv_slam/pose_graph_optimization.h"
#include "mutex"
#include "thread"
#include "pcl/filters/voxel_grid.h"
#include "pcl_conversions/pcl_conversions.h"
#include "pcl/common/transforms.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_eigen/tf2_eigen.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include <boost/serialization/base_object.hpp>
#include <boost/archive/binary_iarchive.hpp>
#include <boost/archive/binary_oarchive.hpp>
#include "boost/serialization/serialization.hpp"
#include <boost/serialization/export.hpp>
#include <boost/serialization/version.hpp>
#include "boost/serialization/shared_ptr.hpp"
#include "boost/archive/binary_iarchive.hpp"
#include "boost/archive/binary_oarchive.hpp"
#include "boost/serialization/map.hpp"
#include "pcl/common/io.h"
#include "pcl/filters/random_sample.h"
#include "tuple"
#include "iterator"
#include "nav_msgs/msg/path.hpp"
#include "zip.h"
#include "tbv_slam/safe_queue.h"
#include "cfear_radarodometry/eval_trajectory.h"
#include "place_recognition_radar/EvaluationManager.h"
#include "tbv_slam/ceresoptimizer.h"
#include "tbv_slam/posegraph.h"



namespace tbv_slam{
  
class LocalizationVis{

public:
  class Parameters{
  public:

    Parameters() {}

    void getParametersFromRos(const rclcpp::Node::SharedPtr& nh);

    std::string optimized_map_topic_ = "map";
    std::string constraints_loop_topic_ = "loop_constraints";
    std::string constraints_odom_topic_ = "odom_constraints";
    std::string constraints_candidate_topic_ = "candidate_constraints";
    std::string constraints_gt_loop_topic_ = "gt_loop_constraints";
    std::string gt_path_topic_ = "gt_path";

    std::string world_frame = "world";

    int Tupd = 2.0;
    int skip_frames = 1;
    bool disable_odom_constraints_ = false;
    bool visualization_enabled_  = true;
    bool threading = true;
  };

  LocalizationVis(PoseGraphPtr graph, const Parameters& par = LocalizationVis::Parameters());
  LocalizationVis(simple_graph simple_graph, const Parameters& par = LocalizationVis::Parameters());

  void ProcessFrame(const int reference_node_id, RadarScan& scan);

  static void pubTFForPose(const std::vector<Eigen::Affine3d>& pose, const std::vector<std::string>& name, const rclcpp::Time& t);



private:

  std_msgs::msg::ColorRGBA red, green, blue;

  void CalculateMaps();

  void VisualizeThread();

  visualization_msgs::msg::Marker CreateDefaultMarker(const std::string &ns="");

  void PublishConstraints( ConstraintsHandler& constraints, RadarScanHandler& scans);

  visualization_msgs::msg::MarkerArray ConstraintsToMarker(ConstraintType ct, ConstraintsHandler& ch,  RadarScanHandler& sh, const std_msgs::msg::ColorRGBA& color, bool absolute, bool ground_truth, const double& z_offset = 0);

  LocalizationVis::Parameters par_;

  simple_graph simple_graph_;
  PoseGraphPtr graph_;
  std::thread *th;
  bool despawn_thread_ = false;
  bool force_update_ = false;

  pcl::PointCloud<pcl::PointXYZI>::Ptr merged_, merged_gt_, submap_, scan_, gt_;
  nav_msgs::msg::Path gt_path_, est_path_, ref_path_;
  std::vector<Eigen::Affine3d> ref_gt_poses_, ref_poses_;

  std::vector<double> sq_errors_x, sq_errors_y, sq_errors_transl;


  rclcpp::Node::SharedPtr nh_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr vis_clouds, vis_gt_clouds, vis_submap, vis_scan, vis_gt;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_odom_constraint, pub_loop_constraint, pub_candidate_constraint, pub_text_constraint;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_gt_path, pub_est_path, pub_ref_path;
  tf2_ros::TransformBroadcaster Tb;
};

}

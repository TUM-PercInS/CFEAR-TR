#pragma once
#include <rclcpp/rclcpp.hpp>


#include <Eigen/Eigen>
#include <tf2_eigen/tf2_eigen.hpp>


#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "pcl/io/pcd_io.h"

#include <fstream>
#include "message_filters/subscriber.h"
#include "tf2_ros/message_filter.h"
#include "tf2_ros/transform_listener.h"

#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include <visualization_msgs/msg/marker_array.hpp>
#include "pcl_conversions/pcl_conversions.h"

#include <time.h>
#include <cstdio>

#include <geometry_msgs/msg/transform.hpp>
#include "cfear_radarodometry/utils.h"

#include "cfear_radarodometry/pointnormal.h"
#include "tf2_ros/transform_broadcaster.h"
#include "cfear_radarodometry/n_scan_normal.h"
#include "cfear_radarodometry/statistics.h"
#include "std_msgs/msg/color_rgba.hpp"
#include "cfear_radarodometry/types.h"
#include "cfear_radarodometry/eval_trajectory.h"
#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/opencv.hpp>

namespace CFEAR_Radarodometry {

typedef std::vector<RadarScan> PoseScanVector;

class OdometryKeyframeFuser {

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

public:
  class Parameters {

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

  public:

    Parameters() {}
    std::string scan_registered_latest_topic = "radar_registered";
    std::string scan_registered_keyframe_topic = "radar_registered_keyframe";
    std::string odom_latest_topic = "radar_odom";
    std::string odom_keyframe_topic = "radar_odom_keyframe";
    std::string odometry_link_id = "world";
    std::string input_points_topic = "/Navtech/Filtered";
    std::string cost_type = "P2L";
    weightoption weight_opt = weightoption::Uniform;

    bool visualize = true;
    int submap_scan_size = 3;
    int localization_window_size = 5; // How many scans to use for localization, default is 5
    bool weight_intensity_ = false;

    bool use_guess = true, disable_registration = false, soft_constraint = false;
    bool compensate = true, radar_ccw = false;
    bool use_keyframe = true, enable_filter = false, use_raw_pointcloud = false;
    double res = 3.5;
    double min_keyframe_dist_ = 1.5, min_keyframe_rot_deg_ = 5; //5;
    std::string loss_type_ = "Huber";
    double loss_limit_ = 0.1;
    double covar_scale_ = 1.0;
    double regularization_ = 0.0;

    bool publish_tf_ = true;
    bool store_graph = false;
/**/
    void getParametersFromRos(const rclcpp::Node::SharedPtr& param_nh){
      param_nh->declare_parameter<std::string>("input_points_topic", "/Navtech/Filtered");
      param_nh->declare_parameter<std::string>("scan_registered_latest_topic", "radar_registered");
      param_nh->declare_parameter<std::string>("scan_registered_keyframe_topic", "radar_registered_keyframe");
      param_nh->declare_parameter<std::string>("odom_latest_topic", "radar_odom");
      param_nh->declare_parameter<std::string>("odom_keyframe_topic", "radar_odom_keyframe");

      param_nh->declare_parameter<std::string>("odometry_link_id", "world");
      param_nh->declare_parameter<bool>("visualize", true);

      param_nh->declare_parameter<bool>("use_raw_pointcloud", false);
      param_nh->declare_parameter<int>("submap_scan_size", 3);
      param_nh->declare_parameter<int>("localization_window_size", 0);

      param_nh->declare_parameter<double>("res", 3.0);
      param_nh->declare_parameter<double>("downsample_factor", 1.0);

      param_nh->declare_parameter<double>("registered_min_keyframe_dist", 1.5);
      param_nh->declare_parameter<double>("min_keyframe_rot_deg", 5.0);
      param_nh->declare_parameter<bool>("use_keyframe", true);
      param_nh->declare_parameter<bool>("use_guess", true);
      param_nh->declare_parameter<bool>("radar_ccw", false);
      param_nh->declare_parameter<bool>("disable_registration", false);
      param_nh->declare_parameter<bool>("soft_constraint", false);
      param_nh->declare_parameter<bool>("compensate", true);
      param_nh->declare_parameter<bool>("store_graph", false);
      param_nh->declare_parameter<std::string>("cost_type", "P2L");

      param_nh->declare_parameter<std::string>("loss_type", "Huber");
      param_nh->declare_parameter<double>("loss_limit", 0.1);
      param_nh->declare_parameter<double>("covar_scale", 1.0);
      param_nh->declare_parameter<double>("regularization", 0.0);
      param_nh->declare_parameter<bool>("weight_intensity", false);
      param_nh->declare_parameter<int>("weight_option", 0);
      param_nh->declare_parameter<bool>("publish_tf", false);

      input_points_topic = param_nh->get_parameter("input_points_topic").as_string();
      scan_registered_latest_topic = param_nh->get_parameter("scan_registered_latest_topic").as_string();
      scan_registered_keyframe_topic = param_nh->get_parameter("scan_registered_keyframe_topic").as_string();
      odom_latest_topic = param_nh->get_parameter("odom_latest_topic").as_string();
      odom_keyframe_topic = param_nh->get_parameter("odom_keyframe_topic").as_string();

      odometry_link_id = param_nh->get_parameter("odometry_link_id").as_string();
      visualize = param_nh->get_parameter ("visualize").as_bool();

      use_raw_pointcloud = param_nh->get_parameter("use_raw_pointcloud").as_bool();
      submap_scan_size = param_nh->get_parameter("submap_scan_size").as_int();
      localization_window_size = param_nh->get_parameter("localization_window_size").as_int();

      res = param_nh->get_parameter("res").as_double();
      double d_factor;
      d_factor = param_nh->get_parameter("downsample_factor").as_double();
      MapPointNormal::downsample_factor = d_factor;

      min_keyframe_dist_ = param_nh->get_parameter("registered_min_keyframe_dist").as_double();
      min_keyframe_rot_deg_ = param_nh->get_parameter("min_keyframe_rot_deg").as_double();
      use_keyframe = param_nh->get_parameter("use_keyframe").as_bool();
      use_guess = param_nh->get_parameter("use_guess").as_bool();
      radar_ccw = param_nh->get_parameter("radar_ccw").as_bool();
      disable_registration = param_nh->get_parameter("disable_registration").as_bool();
      soft_constraint = param_nh->get_parameter("soft_constraint").as_bool();
      compensate = param_nh->get_parameter("compensate").as_bool();
      store_graph = param_nh->get_parameter("store_graph").as_bool();
      cost_type = param_nh->get_parameter("cost_type").as_string();

      loss_type_ = param_nh->get_parameter("loss_type").as_string();
      loss_limit_ = param_nh->get_parameter("loss_limit").as_double();
      covar_scale_ = param_nh->get_parameter("covar_scale").as_double();
      regularization_ = param_nh->get_parameter("regularization").as_double();
      weight_intensity_ = param_nh->get_parameter("weight_intensity").as_bool();
      weight_opt = static_cast<weightoption>(param_nh->get_parameter("weight_option").as_int());
      publish_tf_ = param_nh->get_parameter("publish_tf").as_bool();
    }
/**/
    const std::string ToString() const {
      std::ostringstream stringStream;
      stringStream << "input_points_topic, "<<input_points_topic<<std::endl;
      stringStream << "scan_registered_latest_topic, "<<scan_registered_latest_topic<<std::endl;
      stringStream << "scan_registered_keyframe_topic, "<<scan_registered_keyframe_topic<<std::endl;
      stringStream << "odom_latest_topic, "<<odom_latest_topic<<std::endl;
      stringStream << "odom_keyframe_topic, "<<odom_keyframe_topic<<std::endl;
      stringStream << "use raw pointcloud, "<<std::boolalpha<<use_raw_pointcloud<<std::endl;
      stringStream << "submap keyframes, "<<submap_scan_size<<std::endl;
      stringStream << "localization window size, "<<localization_window_size<<std::endl;
      stringStream << "resolution r,"<<res<<std::endl;
      stringStream << "resample factor f, "<<MapPointNormal::downsample_factor<<std::endl;
      stringStream << "min. sensor distance [m], "<<min_keyframe_dist_<<std::endl;
      stringStream << "min. sensor rot. [deg], "<<min_keyframe_rot_deg_<<std::endl;
      stringStream << "use keyframe, "<<std::boolalpha<<use_keyframe<<std::endl;
      stringStream << "use initial guess, "<<std::boolalpha<<use_guess<<std::endl;
      stringStream << "radar reversed, "<<std::boolalpha<<radar_ccw<<std::endl;
      stringStream << "disable registration, "<<std::boolalpha<<disable_registration<<std::endl;
      stringStream << "soft velocity constraint, "<<std::boolalpha<<soft_constraint<<std::endl;
      stringStream << "compensate, "<<std::boolalpha<<compensate<<std::endl;
      stringStream << "cost type, "<<cost_type<<std::endl;
      stringStream << "loss type, "<<loss_type_<<std::endl;
      stringStream << "loss limit, "<<std::to_string(loss_limit_)<<std::endl;
      stringStream << "covar scale, "<<std::to_string(covar_scale_)<<std::endl;
      stringStream << "regularization, "<<std::to_string(regularization_)<<std::endl;
      stringStream << "weight intensity, "<<std::boolalpha<<weight_intensity_<<std::endl;
      stringStream << "publish_tf, "<<std::boolalpha<<publish_tf_<<std::endl;
      stringStream << "store graph, "<<store_graph<<std::endl;
      stringStream << "Weight, "<<weight_opt<<std::endl;
      return stringStream.str();
    }
  };

  RadarScan scan_, last_scan_;
  bool updated = false;

protected:
  Eigen::Affine3d Tprev_fused, T_prev, Tmot;
  Eigen::Affine3d Tcurrent;
  Covariance cov_current;
  std::shared_ptr<n_scan_normal_reg> radar_reg = NULL;
  PoseScanVector keyframes_;
  simple_graph graph_;
  simple_graph reference_graph_;
  int reference_graph_id_;

  unsigned int frame_nr_ = 0, nr_callbacks_ = 0;
  double distance_traveled = 0.0;
  const double Tsensor = 1.0/4.0;

  Parameters par;
  rclcpp::Node::SharedPtr nh_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_callback;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pose_current_publisher, pose_keyframe_publisher;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubsrc_cloud_latest, pub_cloud_keyframe;
  tf2_ros::TransformBroadcaster Tbr;

public:

  OdometryKeyframeFuser(const Parameters& pars, const rclcpp::Node::SharedPtr& nh, const bool disable_callback = false, const bool load_parameters_from_ros = false);

  void pointcloudCallback(pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud_filtered,  pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud_filtered_peaks,  Eigen::Affine3d &Tcurr, const rclcpp::Time& t, Covariance &cov_curr);


  void setInitialPose(const Eigen::Affine3d& Tinit) {
    Tcurrent = Tinit;
    T_prev = Tinit;
  }

  std::string GetStatus(){return "Distance traveled: "+std::to_string(distance_traveled)+", nr sensor readings: "+std::to_string(frame_nr_);}

  void SaveGraph(const std::string& path);

  void AddGroundTruth(poseStampedVector& gt_vek);

  inline std::pair<RadarScan, std::vector<Constraint3d>> GetLastNode() {
    if (!graph_.empty()) {
      return graph_.back();
    }
    else {
      return std::make_pair(RadarScan(), std::vector<Constraint3d>());
    }
  }

  inline void SetReferenceGraph(simple_graph& graph) {
    reference_graph_ = graph;
  }

  inline void SetReferenceId(int id) {
    reference_graph_id_ = id;
  }

private: 

  bool AccelerationVelocitySanityCheck(const Eigen::Affine3d& Tmot_prev, const Eigen::Affine3d& Tmot_curr);

  bool KeyFrameBasedFuse(const Eigen::Affine3d& diff, bool use_keyframe, double min_keyframe_dist, double min_keyframe_rot_deg);

  void AddToGraph(PoseScanVector& reference, RadarScan& scan,  const Eigen::Matrix<double,6,6>& Cov);

  nav_msgs::msg::Odometry FormatOdomMsg(const Eigen::Affine3d& T, const rclcpp::Time& t, Matrix6d &Cov);

  sensor_msgs::msg::PointCloud2::SharedPtr FormatScanMsg(pcl::PointCloud<pcl::PointXYZI>& cloud_in, Eigen::Affine3d& T);

  void processFrame(pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud_filtered, pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud_peaks, const rclcpp::Time& t);

  void pointcloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud_filtered);

};

void AddToReference(PoseScanVector& reference, RadarScan& scan, size_t submap_scan_size);

void FormatScans(const PoseScanVector& reference,
                 const MapNormalPtr& Pcurrent,
                 const Eigen::Affine3d& Tcurrent,
                 std::vector<Matrix6d>& cov_vek,
                 std::vector<MapNormalPtr>& scans_vek,
                 std::vector<Eigen::Affine3d>& T_vek,
                 const simple_graph& reference_graph = simple_graph(),
                 const int id = 0, 
                 const int localization_window_size = 5
                 );

void FormatScansOdometry(const PoseScanVector& reference,
                 const MapNormalPtr& Pcurrent,
                 const Eigen::Affine3d& Tcurrent,
                 std::vector<Matrix6d>& cov_vek,
                 std::vector<MapNormalPtr>& scans_vek,
                 std::vector<Eigen::Affine3d>& T_vek);

void FormatScansLocalization(const MapNormalPtr& Pcurrent,
                 const Eigen::Affine3d& Tcurrent,
                 std::vector<Matrix6d>& cov_vek,
                 std::vector<MapNormalPtr>& scans_vek,
                 std::vector<Eigen::Affine3d>& T_vek,
                 const simple_graph& reference_graph = simple_graph(),
                 const int id = 0, 
                 const int localization_window_size = 5
                 );

}



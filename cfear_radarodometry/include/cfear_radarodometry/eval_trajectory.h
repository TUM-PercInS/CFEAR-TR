#pragma once


#include <iostream>
#include <string>

#include <rclcpp/rclcpp.hpp>


#include <nav_msgs/msg/odometry.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include "boost/filesystem.hpp"
#include <sensor_msgs/msg/image.hpp>
#include "rclcpp/time.hpp"
#include "vector"
#include "eigen3/Eigen/Eigen"
#include "eigen3/Eigen/StdVector"
#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
#include "eigen3/Eigen/SVD"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_eigen/tf2_eigen.hpp"
#include "numeric"
#include "pcl/io/io.h"
#include "pcl/io/pcd_io.h"
#include "pcl/common/transforms.h"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "pcl/2d/convolution.h"
#include "pcl/filters/random_sample.h"
#include "pcl_conversions/pcl_conversions.h"
#include "pcl/filters/radius_outlier_removal.h"
#include "cfear_radarodometry/types.h"

namespace CFEAR_Radarodometry {

struct poseStamped {
  Eigen::Affine3d pose;
  Covariance cov;
  rclcpp::Time t;
  poseStamped(){};
  poseStamped(const Eigen::Affine3d & _pose, const Covariance & _cov, const rclcpp::Time & _t):pose(_pose),cov(_cov),t(_t){};
  nav_msgs::msg::Odometry toOdomMsg() const {
    nav_msgs::msg::Odometry msg;
    msg.header.stamp = t;
    msg.pose.pose = tf2::toMsg(pose);
    // Fill covariance
    for (int i = 0; i < 6; ++i) {
      for (int j = 0; j < 6; ++j) {
        msg.pose.covariance[i * 6 + j] = cov(i, j);
      }
    }
    return msg;
  }
};
typedef std::vector<poseStamped, Eigen::aligned_allocator<poseStamped>> poseStampedVector;
typedef message_filters::sync_policies::ApproximateTime<nav_msgs::msg::Odometry, nav_msgs::msg::Odometry> double_odom;




class EvalTrajectory
{
public:

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
  class Parameters
  {
  public:
    Parameters() {}
    std::string est_output_dir = "", gt_output_dir = "", boreas_output_dir = "";
    std::string sequence = "", method = "", ref_sequence = "";
    std::string odom_est_topic = "", odom_gt_topic = "";
    //int job_nr = -1;
    bool save_pcd = false;
    bool synced_callback = true;
/**/
    void GetParametersFromRos(const rclcpp::Node::SharedPtr& param_nh){
      param_nh->declare_parameter<std::string>("est_topic", "/lidar_odom");
      param_nh->declare_parameter<std::string>("gt_topic", "/gt");
      param_nh->declare_parameter<std::string>("est_output_dir", "");
      param_nh->declare_parameter<std::string>("gt_output_dir", "");
      param_nh->declare_parameter<std::string>("bag_name", "");
      param_nh->declare_parameter<std::string>("method", "");
      param_nh->declare_parameter<bool>("save_pcd", false);
      param_nh->declare_parameter<bool>("synced_callback", true);
      odom_est_topic = param_nh->get_parameter("est_topic").as_string();
      odom_gt_topic = param_nh->get_parameter("gt_topic").as_string();
      est_output_dir = param_nh->get_parameter("est_output_dir").as_string();
      gt_output_dir = param_nh->get_parameter("gt_output_dir").as_string();
      sequence = param_nh->get_parameter("bag_name").as_string();
      method = param_nh->get_parameter("method").as_string();
      save_pcd = param_nh->get_parameter("save_pcd").as_bool();
      synced_callback = param_nh->get_parameter("synced_callback").as_bool();
    }
/**/
    const std::string ToString() const {
      std::ostringstream stringStream;
      stringStream << "odom_est_topic, "<<odom_est_topic<<std::endl;
      stringStream << "gt_topic, "<<odom_gt_topic<<std::endl;
      stringStream << "est_output_dir, "<<est_output_dir<<std::endl;
      stringStream << "gt_output_dir, "<<gt_output_dir<<std::endl;
      stringStream << "sequence, "<<sequence<<std::endl;
      stringStream << "ref_sequence, "<<ref_sequence<<std::endl;
      stringStream << "save pcd, "<<save_pcd<<std::endl;
      stringStream << "method, "<<method<<std::endl;
      return stringStream.str();
    }
  };




  EvalTrajectory(const EvalTrajectory::Parameters& pars, const rclcpp::Node::SharedPtr& nh, const bool disable_callback = false);

  void CallbackSynchronized(const nav_msgs::msg::Odometry::ConstSharedPtr& msg_est, const nav_msgs::msg::Odometry::ConstSharedPtr& msg_gt);

  void CallbackEigen(const poseStamped& Test, const poseStamped& Tgt);

  std::string DatasetToSequence(const std::string& dataset);

  void CallbackGT(const nav_msgs::msg::Odometry::ConstSharedPtr &msg);

  void CallbackEst(const nav_msgs::msg::Odometry::ConstSharedPtr &msg);

  void Save();

  void CallbackGTEigen(const poseStamped& Tgt);

  void CallbackESTEigen(const poseStamped& Test);
  
  size_t GetSize(){return std::min(gt_vek.size(),est_vek.size());}

  poseStampedVector& GetGtVek(){return gt_vek; }
  
  bool Interpolate(const rclcpp::Time& t, poseStamped& Tinterpolated) {
    auto init_guess = gt_vek.begin();
    return Interpolate(t, Tinterpolated, init_guess); 
  }


private:

  void One2OneCorrespondance();

  bool SearchByTime(const rclcpp::Time& t, poseStampedVector::iterator& itr);

  bool Interpolate(const rclcpp::Time& t, poseStamped& Tinterpolated, poseStampedVector::iterator& itr);

  Eigen::Affine3d pose_interp(double t, double t1, double t2,Eigen::Affine3d const& aff1, Eigen::Affine3d const& aff2);

  void Write(const std::string& path, const poseStampedVector& v);

  void WriteTUM(const std::string& path, const poseStampedVector& v);

  void WriteCov(const std::string& path, const poseStampedVector& v);

  void WriteBoreas(const std::string& path, const poseStampedVector& v);

  poseStampedVector::iterator FindElement(const rclcpp::Time& t);

  Parameters par;

  rclcpp::Node::SharedPtr nh_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_est, sub_gt;
  tf2_ros::TransformBroadcaster br;
  std::shared_ptr<message_filters::Subscriber<nav_msgs::msg::Odometry>> pose_sub_gt = NULL, pose_sub_est = NULL;
  std::shared_ptr<message_filters::Synchronizer<double_odom>> sync = NULL;

  poseStampedVector est_vek, gt_vek;

};

Eigen::Affine3d best_fit_transform(const Eigen::MatrixXd &A, const Eigen::MatrixXd &B);

}

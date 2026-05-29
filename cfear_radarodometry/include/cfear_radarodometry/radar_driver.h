#pragma once

#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
#include "sensor_msgs/msg/image.hpp"
#include <cv_bridge/cv_bridge.hpp>
#include <image_transport/image_transport.hpp>
#include <rclcpp/rclcpp.hpp>

#include "pcl_conversions/pcl_conversions.h"
#include "cfear_radarodometry/radar_filters.h"
#include "cfear_radarodometry/statistics.h"
#include "cfear_radarodometry/pointnormal.h"


namespace CFEAR_Radarodometry  {

class radarDriver
{
public:
  class Parameters
  {
  public:
    Parameters() {}

    float z_min = 60; // min power
    float range_res = 0.0438;
    int azimuths = 400, k_strongest = 12;
    float min_distance = 2.5, max_distance = 200;
    std::string radar_frameid = "sensor_est", topic_filtered = "/Navtech/Filtered";
    std::string dataset = "oxford";
/**/
    void getParametersFromRos(const rclcpp::Node::SharedPtr& param_nh){
      param_nh->declare_parameter<float>("range_res", 0.0438);
      param_nh->declare_parameter<float>("z_min", 60.0);
      param_nh->declare_parameter<float>("min_distance", 2.5);
      param_nh->declare_parameter<float>("max_distance", 130.0);
      param_nh->declare_parameter<int>("kstrongest", 12);
      param_nh->declare_parameter<std::string>("topic_filtered", "/Navtech/Filtered");
      param_nh->declare_parameter<std::string>("radar_frameid", "sensor_est");
      param_nh->declare_parameter<std::string>("dataset", "oxford");

      range_res = param_nh->get_parameter("range_res").as_double();
      z_min = param_nh->get_parameter("z_min").as_double();
      min_distance = param_nh->get_parameter("min_distance").as_double();
      max_distance = param_nh->get_parameter("max_distance").as_double();
      k_strongest = param_nh->get_parameter("kstrongest").as_int();
      topic_filtered = param_nh->get_parameter("topic_filtered").as_string();
      radar_frameid = param_nh->get_parameter("radar_frameid").as_string();
      dataset = param_nh->get_parameter("dataset").as_string();
    }
/**/
    const std::string ToString() const {
      std::ostringstream stringStream;
      stringStream << "range res, "<<range_res<<std::endl;
      stringStream << "z min, "<<z_min<<std::endl;
      stringStream << "min distance, "<<min_distance<<std::endl;
      stringStream << "max distance, "<<max_distance<<std::endl;
      stringStream << "k strongest, "<<k_strongest<<std::endl;
      stringStream << "topic_filtered, "<<topic_filtered<<std::endl;
      stringStream << "radar_frameid, "<<radar_frameid<<std::endl;
      stringStream << "dataset, "<<dataset<<std::endl;

      return stringStream.str();
    }
  };

  radarDriver(const Parameters& pars, const rclcpp::Node::SharedPtr& nh, const bool disable_callback = false, const bool load_parameters_from_ros = false);

  ~radarDriver(){}

  void CallbackCVImage(const cv::Mat& radar_image_polar, const rclcpp::Time& tstamp, pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud, pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud_peaks);

  cv::Mat cv_polar_image;
  rclcpp::Time timestamp;
  


private:

  void Callback(const sensor_msgs::msg::Image::ConstSharedPtr &radar_image_polar);

  void Process();

  Parameters par;
  std::vector<double> azimuth_angles;
  rclcpp::Node::SharedPtr nh_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_filtered_, pub_peaks_;
  image_transport::Publisher pub;
  image_transport::ImageTransport it;

  pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_filtered_, cloud_filtered_peaks_;
};

}

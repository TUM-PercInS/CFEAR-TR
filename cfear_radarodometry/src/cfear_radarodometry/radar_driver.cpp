#include "cfear_radarodometry/radar_driver.h"

namespace CFEAR_Radarodometry {

radarDriver::radarDriver(const Parameters& pars, const rclcpp::Node::SharedPtr& nh, bool disable_callback, bool load_parameters_from_ros):par(pars),nh_(nh), it(nh_) {

  if (load_parameters_from_ros)
    par.getParametersFromRos(nh_);
  std::cout << "Radar Driver parameters: \n" << par.ToString() << std::endl;
  pub_filtered_ = nh_->create_publisher<sensor_msgs::msg::PointCloud2>(par.topic_filtered, 1000);
  pub_peaks_ = nh_->create_publisher<sensor_msgs::msg::PointCloud2>(par.topic_filtered+"_peaks", 1000);

  if(!disable_callback){
    sub = nh_->create_subscription<sensor_msgs::msg::Image>("/Navtech/Polar", 1000, std::bind(&radarDriver::Callback, this, std::placeholders::_1));
  }
}

void radarDriver::Process(){

  cloud_filtered_ = pcl::PointCloud<pcl::PointXYZI>::Ptr(new pcl::PointCloud<pcl::PointXYZI>());
  cloud_filtered_peaks_ = pcl::PointCloud<pcl::PointXYZI>::Ptr(new pcl::PointCloud<pcl::PointXYZI>());
  
  StructuredKStrongest filt(cv_polar_image, par.z_min, par.k_strongest, par.min_distance, par.range_res, azimuth_angles);
  filt.getPeaksFilteredPointCloud(cloud_filtered_, false);
  filt.getPeaksFilteredPointCloud(cloud_filtered_peaks_, true);

  //Fill header
  cloud_filtered_peaks_->header.frame_id = cloud_filtered_->header.frame_id = par.radar_frameid;
  sensor_msgs::msg::PointCloud2::SharedPtr pc_msg_filtered(new sensor_msgs::msg::PointCloud2);
  sensor_msgs::msg::PointCloud2::SharedPtr pc_msg_peaks(new sensor_msgs::msg::PointCloud2);
  pcl::toROSMsg(*cloud_filtered_peaks_, *pc_msg_peaks);
  pcl::toROSMsg(*cloud_filtered_, *pc_msg_filtered);
  pc_msg_peaks->header.stamp = timestamp;
  pc_msg_filtered->header.stamp = timestamp;

  pub_filtered_->publish(*pc_msg_filtered);
  pub_peaks_->publish(*pc_msg_peaks);
}

void radarDriver::Callback(const sensor_msgs::msg::Image::ConstSharedPtr &radar_image_polar){
  if(radar_image_polar==NULL){
    std::cerr<<"Radar image NULL"<<std::endl;
    exit(0);
  }
  auto t0 = std::chrono::system_clock::now();;
  cv_polar_image = cv_bridge::toCvCopy(radar_image_polar, sensor_msgs::image_encodings::MONO8)->image;
  timestamp = rclcpp::Time(radar_image_polar->header.stamp).seconds() < 0.001 ? nh_->get_clock()->now() : rclcpp::Time(radar_image_polar->header.stamp); //rosparam set use_sim_time true
  cv::resize(cv_polar_image,cv_polar_image,cv::Size(), 1, 1, cv::INTER_NEAREST);
  rotate(cv_polar_image, cv_polar_image, cv::ROTATE_90_COUNTERCLOCKWISE);
  Process();
  auto t1 = std::chrono::system_clock::now();
  CFEAR_Radarodometry::timing.Document("Filtering",CFEAR_Radarodometry::ToMs(t1-t0));
}

void radarDriver::CallbackCVImage(const cv::Mat& radar_image_polar, const rclcpp::Time& tstamp, pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud, pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud_peaks){
  auto t0 = std::chrono::system_clock::now();
  cv_polar_image = radar_image_polar;
  
  if (par.dataset=="boreas") {
    timestamp = tstamp;

    rclcpp::Time upgrade_time = rclcpp::Time(1632182400, 0);  // before: resolution = 0.0596, after: resolution = 0.04381

    if (tstamp.seconds() < upgrade_time.seconds()) {
        par.range_res = 0.0596;
    } else {
        par.range_res = 0.04381;
    }
    
    const double encoder_size = 5600.0; 
    azimuth_angles.clear();
    int rows = cv_polar_image.rows;
    azimuth_angles.reserve(rows);
    for (int i = rows; i > 0; --i) {
      // Get pointer to the 8th and 9th columns (bytes) for this row
      const uchar* row_ptr = cv_polar_image.ptr<uchar>(i-1);
      // Combine bytes as little-endian uint16
      uint16_t val = static_cast<uint16_t>(row_ptr[8]) | (static_cast<uint16_t>(row_ptr[9]) << 8);
      double azimuth = ( 2. - (static_cast<double>(val) / encoder_size * 2.0 - 1.0/400.0))* static_cast<double>(M_PI);
      azimuth_angles.push_back(azimuth);
    }

    cv::Mat cv_polar_image_wo_metadata;
    cv_polar_image_wo_metadata = cv_polar_image.colRange(11, cv_polar_image.cols).clone();
    cv::Mat cv_polar_image_flipped;
    cv::flip(cv_polar_image_wo_metadata, cv_polar_image_flipped, 0);
    cv_polar_image = cv_polar_image_flipped;
  }
  else if (par.dataset=="oxford") {
    timestamp = tstamp;

    const double encoder_size = 5600.0; 
    azimuth_angles.clear();
    int rows = cv_polar_image.rows;
    azimuth_angles.reserve(rows);
    for (int i = 0; i < rows; ++i) {
      // Get pointer to the 8th and 9th columns (bytes) for this row
      const uchar* row_ptr = cv_polar_image.ptr<uchar>(i);
      // Combine bytes as little-endian uint16
      uint16_t val = static_cast<uint16_t>(row_ptr[8]) | (static_cast<uint16_t>(row_ptr[9]) << 8);
      double azimuth = ((static_cast<double>(val) / encoder_size * 2.0 + 1.0/400.0))* static_cast<double>(M_PI);
      azimuth_angles.push_back(azimuth);
    }

    cv::Mat cv_polar_image_wo_metadata;
    cv_polar_image = cv_polar_image.colRange(11, cv_polar_image.cols).clone();
  }
  else {
    timestamp = tstamp;
    cv::resize(cv_polar_image,cv_polar_image,cv::Size(), 1, 1, cv::INTER_NEAREST);
    rotate(cv_polar_image, cv_polar_image, cv::ROTATE_90_COUNTERCLOCKWISE);
  }
  timestamp = timestamp.seconds() < 0.001 ? nh_->get_clock()->now() : timestamp; //rosparam set use_sim_time true
  Process();
  auto t1 = std::chrono::system_clock::now();;
  CFEAR_Radarodometry::timing.Document("Filtering",CFEAR_Radarodometry::ToMs(t1-t0));
  
  cloud = cloud_filtered_;
  cloud->header = cloud_filtered_->header;
  cloud_peaks = cloud_filtered_peaks_;
  cloud_peaks->header = cloud_filtered_peaks_->header;
}

} //namespace CFEAR_Radarodometry
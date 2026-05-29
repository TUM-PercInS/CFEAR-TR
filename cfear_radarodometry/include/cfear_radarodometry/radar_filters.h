#pragma once

// STL
#include <iostream>
#include <cmath>
#include <vector>
#include <functional>
#include <numeric>

// OpenCv
#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <cv_bridge/cv_bridge.hpp>

// PCL
#include <pcl/common/common_headers.h>
#include "pcl_conversions/pcl_conversions.h"
#include "unordered_map"
#include "statistics.h"

namespace CFEAR_Radarodometry
{

class StructuredKStrongest
{
  public:

  typedef std::pair<uchar,int> intensity_range;

  StructuredKStrongest(const cv::Mat& radar_image, const int z_min, const int k_strongest, const double min_distance, const double range_res, const std::vector<double>& azimuth_angles = std::vector<double>());

  void getPeaksFilteredPointCloud(pcl::PointCloud<pcl::PointXYZI>::Ptr& output_pointcloud, bool peaks = false);

protected:

  void getPeaksFilteredPointCloud(pcl::PointCloud<pcl::PointXYZI>::Ptr& output_pointcloud, const std::vector<std::vector<intensity_range>>& vek);

  void FilterKstrongest();

  void AxialNonMaxSupress();

  inline void InsertStrongestK(std::vector<intensity_range>& sorted, const intensity_range& p);

  int z_min_, k_strongest_;
  double min_distance_, range_res_;
  const int nb_ranges;
  const int nb_azimuths;

  cv::Mat raw_input_;

  cv::Mat sparse_filtered_;
  std::vector<std::vector<intensity_range>> dense_filtered_;
  std::vector<std::vector<intensity_range>> dense_filtered_peaks_;
  std::vector<double> azimuth_angles;
};


}

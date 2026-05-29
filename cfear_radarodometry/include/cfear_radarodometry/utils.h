#pragma once
#include "pcl/io/pcd_io.h"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "pcl/point_types.h"
#include <time.h>
#include <fstream>
#include <cstdio>
#include <rclcpp/rclcpp.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include "pcl/point_cloud.h"
#include <Eigen/Eigen>
#include "tuple"
#include "list"
#include "ceres/autodiff_cost_function.h"
//#include "ceres/local_parameterization.h"
#include "ceres/ceres.h"
#include "angles/angles.h"

namespace CFEAR_Radarodometry {

inline double GetRelTimeStamp(const double x, const double y, const bool ccw){
  double a = atan2(y, x);
  double d = ((a > 0.00001   ? a : (2*M_PI + a))  / (2*M_PI));
  //d += (std::hypot(x, y)-125.) / (250. * 400);
  return ccw ? -(d-0.5) : (d-0.5);
}

void Compensate(pcl::PointCloud<pcl::PointXYZI>& cloud, const std::vector<double>& mot, bool ccw);

void Compensate(pcl::PointCloud<pcl::PointXYZI>& cloud, const Eigen::Affine3d& Tmotion, bool ccw);

void Affine3dToVectorXYeZ(const Eigen::Affine3d& T, std::vector<double>& par);

void Affine3dToEigVectorXYeZ(const Eigen::Affine3d& T, Eigen::Vector3d& par);

Eigen::Vector3d getScaledTranslationVector(const std::vector<double>& parameters, double factor);

Eigen::Matrix3d getScaledRotationMatrix(const std::vector<double>& parameters, double factor);

template <typename T, typename U>
std::string Join( const std::map<T,U>& str_map, const bool first){
  std::stringstream ss;
  ss << std::fixed << std::setprecision(6);
  if(str_map.empty())
    return ss.str();
  else if(str_map.size() == 1)
    ss << str_map.begin()->first;
  else{
    for(auto itr = str_map.begin() ; itr != str_map.end() ; itr++){
      if(first)
        ss <<  itr->first;
      else
        ss << itr->second;
      if( std::next(itr) != str_map.end())
        ss << ",";
    }
  }
  return ss.str();
}
}

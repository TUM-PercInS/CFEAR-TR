#pragma once
#include <Eigen/Eigen>
#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
#include "iostream"
#include "rclcpp/rclcpp.hpp"
#include <fstream>
#include <pcl/io/pcd_io.h>
#include "pcl/filters/voxel_grid.h"
#include "pcl/filters/radius_outlier_removal.h"
#include "pcl/registration/transforms.h"
#include "pcl/common/distances.h"
//#include "pcl_ros/point_cloud.h"
//#include "pcl_ros/publisher.h"
#include "cfear_radarodometry/registration.h"


namespace CorAlignment {

Eigen::Affine3d VectorToAffine3dxyez(const std::vector<double>& vek);

Eigen::Affine3d VectorToAffine3dxyez(double x, double y, double theta);

pcl::PointCloud<pcl::PointXY>::Ptr pcl3dto2d(const pcl::PointCloud<pcl::PointXYZI>::Ptr& input, std::vector<double>& intensity);

void NormalizeIntensity(pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud, double min = 60);


template <typename T>
std::ostream & operator << (std::ostream & os, const std::vector<T> & vec)
{
    for(auto elem : vec)
    {
        os<<elem<< " ";
    }
    return os;
}

const std::string Vec2String(const std::vector<std::string>& vec);


}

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
#include "list"
#include "pcl/filters/voxel_grid.h"
#include "pcl/common/centroid.h"
#include "pcl/point_types.h"

#include "visualization_msgs/msg/marker_array.hpp"
#include "tuple"
#include "pcl/common/transforms.h"
#include <pcl/search/kdtree.h>
#include "tgmath.h"
#include "cfear_radarodometry/statistics.h"
#include "cfear_radarodometry/utils.h"
#include <boost/serialization/serialization.hpp>
#include "boost/serialization/vector.hpp"

#include "cfear_radarodometry/voxel_hash_map.h"

namespace CFEAR_Radarodometry {
class cell;
typedef std::shared_ptr<cell> cellptr;


class cell
{
public:

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  cell(const pcl::PointCloud<pcl::PointXYZI>::Ptr input, const std::vector<int>& pointIdxNKNSearch, const bool weight_intensity, const Eigen::Vector2d& origin = Eigen::Vector2d(0,0));

  cell TransformCopy(const Eigen::Affine2d& T);

  double GetPlanarity(){return scale_;}

  static cell GetIdentityCell(const Eigen::Vector2d& u, const double intensity) { return cell(u,intensity); } // Use only for raw data

  Eigen::Vector2d u_ = Eigen::Vector2d(0,0);
  Eigen::Matrix2d cov_ = Eigen::Matrix2d::Identity()*0.1;
  double scale_;
  Eigen::Vector2d snormal_, orth_normal;
  double lambda_min, lambda_max;
  double sum_intensity_, avg_intensity_;
  size_t Nsamples_;
  bool valid_;

private:

  cell(){}

  cell(const Eigen::Vector2d& u, const double intensity) : // Only for raw data
    u_(u), scale_(1.0), snormal_(1,0), orth_normal(0,1), lambda_min(1),
    lambda_max(1), sum_intensity_(intensity), avg_intensity_(intensity), Nsamples_(1), valid_(true){}

  bool ComputeNormal(const Eigen::Vector2d& origin);


  //EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  friend class boost::serialization::access;
  template<class Archive>
  void serialize(Archive & ar, const unsigned int version)
  {
    ar & u_;
    ar & cov_;
    ar & scale_;
    ar & snormal_;
    ar & lambda_min;
    ar & lambda_max;
    ar & sum_intensity_;
    ar & avg_intensity_;
    ar & Nsamples_;
    ar & valid_;
  }



};

class MapPointNormal;
typedef std::shared_ptr<MapPointNormal> MapNormalPtr;

class MapPointNormal
{


public:

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  MapPointNormal(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cld, float radius, const Eigen::Vector2d& origin = Eigen::Vector2d(0,0), const bool weight_intensity = false, const bool raw = false);

  MapPointNormal(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cld, float radius, std::vector<cell>& cell_orig, const Eigen::Affine3d& T);

  cell& GetCell(const size_t i){return cells[i];}

  std::vector<int> GetClosestIdx(const Eigen::Vector2d&  p, double d);

  std::vector<cell> TransformCells(const Eigen::Affine3d& T);

  Eigen::Vector2d GetMean2d(const size_t  i){ return cells[i].u_.block<2,1>(0,0);}

  Eigen::Matrix2d GetCov2d(const size_t i){ return cells[i].cov_.block<2,2>(0,0);}

  Eigen::Vector2d GetNormal2d(const size_t i){ return cells[i].snormal_.block<2,1>(0,0);}

  pcl::PointCloud<pcl::PointXYZI>::Ptr GetScan(){return input_;}

  size_t GetSize(){return cells.size();}



private:



  MapPointNormal(pcl::PointCloud<pcl::PointXYZI>& cld);

  MapPointNormal(){} // only for boost serialization

  void ComputeHashMapFromCells();

  void ComputeNormals(const Eigen::Vector2d &origin);

  // MEMBER VARIABLES
  std::vector<cell> cells;
  pcl::PointCloud<pcl::PointXYZI>::Ptr input_ = NULL;
  pcl::PointCloud<pcl::PointXY>::Ptr downsampled_ = NULL;
  VoxelHashMap hash_cells;
  float radius_;
  bool weight_intensity_;
  friend class boost::serialization::access;

  template<class Archive>
  void save(Archive & ar, const unsigned int version) const
  {
    // invoke serialization of the base class
    ar & cells;
    ar & input_;
    ar & downsampled_;
    ar & radius_;
    ar & weight_intensity_;
  }

  template<class Archive>
  void load(Archive & ar, const unsigned int version)
  {
    // invoke serialization of the base class
    ar & cells;
    ar & input_;
    ar & downsampled_;
    ar & radius_;
    ar & weight_intensity_;
    hash_cells.AddPoints(downsampled_);
  }
  BOOST_SERIALIZATION_SPLIT_MEMBER()



  public:


  static void PublishMap(const std::string& topic, MapNormalPtr map, const Eigen::Affine3d& T, const std::string& frame_id, const int value=0, float alpha = 1.0);

  static std::map<std::string, rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr> pubs;

  static double downsample_factor;

};

visualization_msgs::msg::Marker DefaultMarker( const rclcpp::Time& time, const std::string& frame);

visualization_msgs::msg::MarkerArray Cells2Markers(std::vector<cell>& cells, const rclcpp::Time& time, const std::string& frame, const int val=0);

void intToRGB(int value,float& red,float& green, float& blue);

}



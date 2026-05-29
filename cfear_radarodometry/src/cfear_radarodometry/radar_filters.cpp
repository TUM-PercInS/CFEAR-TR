#include "cfear_radarodometry/radar_filters.h"

namespace CFEAR_Radarodometry
{

StructuredKStrongest::StructuredKStrongest(const cv::Mat& radar_image, const int z_min, const int k_strongest, const double min_distance, const double range_res, const std::vector<double>& azimuth_angles)
  :z_min_(z_min), k_strongest_(k_strongest), min_distance_(min_distance), range_res_(range_res), nb_ranges(radar_image.cols), nb_azimuths(radar_image.rows), azimuth_angles(azimuth_angles){
  raw_input_ = radar_image;
  if (azimuth_angles.empty()){
    std::cout<<"No azimuth angles provided, assuming uniform distribution"<<std::endl;
    for (int i=0;i<nb_azimuths;i++){
      double theta=(double)(i+1)*2*M_PI/nb_azimuths;
      this->azimuth_angles.push_back(theta);
    }
  }
  sparse_filtered_ = cv::Mat::zeros(nb_azimuths, nb_ranges, CV_8UC1); 
  FilterKstrongest();
}

void StructuredKStrongest::FilterKstrongest(){

  uchar u_zmin = uchar(z_min_);
  dense_filtered_.resize(raw_input_.rows,std::vector<intensity_range>());
  for (size_t bearing = 0; bearing < nb_azimuths; bearing++){
    for (size_t range = 0; range < nb_ranges; range++){
      const uchar intensity = raw_input_.at<uchar>(bearing, range);
      if(intensity < u_zmin )
        continue;

      if( dense_filtered_[bearing].empty() ){

        dense_filtered_[bearing].push_back(std::make_pair(intensity,range));
      }else{
        const intensity_range p = std::make_pair(intensity,range);
        auto it = std::lower_bound(dense_filtered_[bearing].cbegin(), dense_filtered_[bearing].cend(), p); //1
        dense_filtered_[bearing].insert(it, p);
        if(dense_filtered_[bearing].size()>k_strongest_)
          dense_filtered_[bearing].erase(dense_filtered_[bearing].begin());
      }
    }
    for (auto && ir : dense_filtered_[bearing]){
      const int range = ir.second;
      sparse_filtered_.at<uchar>(bearing,range) = raw_input_.at<uchar>(bearing,range);
    }
  }
}
void StructuredKStrongest::AxialNonMaxSupress(){

  const int window_size = 3;
  dense_filtered_peaks_.resize(raw_input_.rows,std::vector<intensity_range>());

  for ( size_t bearing = 0; bearing < nb_azimuths ; bearing++ ){
    std::unordered_map<int,uint16_t> score;
    //Compute score of all points

    for ( auto && ir : dense_filtered_[bearing] ){
      const int masked_range = ir.second; // a range bin in the masked image

      if(masked_range<window_size || masked_range>= nb_ranges-window_size) // outside boundries of polar image
        continue;
      for(int r_n = masked_range-window_size ; r_n <= masked_range+window_size ; r_n++) //Enumerate all ranges that are neighbour to masked points, this make sure all neigbours exists during lookup in the next step
      {
        if(score.find(r_n)==score.end()) // if not already computed score for this bin
        {
          score[r_n] = 0;
          for(int r_nn = r_n - window_size ; r_nn <= r_n + window_size ; r_nn++) // enumerate all neibours
          { //Sum nearby intensities to "Smoothen the curve"
            score[r_n] += (uint16_t)raw_input_.at<uchar>(bearing,r_nn); // score of neighbour "r_n" to "masked point" is sum of r_n's neighbours (sum r_nn)
          }
        }
      }

    }
    //Based on the score, keep all masked points with local maxima in score
    for (auto && ir : dense_filtered_[bearing])
    {
      const int masked_range = ir.second;
      bool largest = true;
      uint16_t pthis =  score[masked_range];
      for(uint16_t i = (uint16_t)1 ; i <= window_size ; i++){
        uint16_t pnext =  score[masked_range + i];
        uint16_t pprev =  score[masked_range - i];
        if(pprev > pthis || pthis < pnext){
          largest = false;
          break;
        }
      }
      if(largest == true)
      {
        const uchar intensity = raw_input_.at<uchar>(bearing,masked_range);
        dense_filtered_peaks_[bearing].push_back(std::make_pair(intensity,masked_range));
      }
      //Enumerate all ranges that are neighbour to masked points
    }
  }
}

void StructuredKStrongest::getPeaksFilteredPointCloud(pcl::PointCloud<pcl::PointXYZI>::Ptr& output_pointcloud, bool peaks){
  if(peaks){
    AxialNonMaxSupress();
    getPeaksFilteredPointCloud(output_pointcloud,dense_filtered_peaks_);
  }
  else
    getPeaksFilteredPointCloud(output_pointcloud,dense_filtered_);
}

void StructuredKStrongest::getPeaksFilteredPointCloud(pcl::PointCloud<pcl::PointXYZI>::Ptr& output_pointcloud, const std::vector<std::vector<intensity_range>>& vek){
  if(output_pointcloud == nullptr)
    output_pointcloud = pcl::PointCloud<pcl::PointXYZI>::Ptr(new pcl::PointCloud<pcl::PointXYZI>());
  assert(output_pointcloud != nullptr);
  assert(nb_azimuths == vek.size() && nb_azimuths > 0);

  const int min_range_bin = (int)ceil(min_distance_/range_res_);
  for (size_t bearing = 0; bearing < nb_azimuths; bearing++){
    const double theta = azimuth_angles[bearing];

    if(vek[bearing].empty())
      continue;

    const double cos_t = cos(theta);
    const double sin_t = sin(theta);
    const double range_res_half = -0.31; // no clue where this comes from, but toronto guys do this as well and it improves the results
    //const double range_res_half = range_res_/2.0;
    for (auto && ir : vek[bearing]){
      const int range = ir.second;
      if(range > min_range_bin){
        pcl::PointXYZI p;
        p.x = (range_res_half + range_res_ * range)* cos_t;
        p.y = (range_res_half + range_res_ * range)* sin_t;
        p.intensity = ir.first;
        p.z = 0; //(p.intensity-z_min_)/10.0;
        output_pointcloud->push_back(p);
      }
    }
  }
}
}

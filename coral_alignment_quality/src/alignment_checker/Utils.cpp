#include "alignment_checker/Utils.h"

namespace CorAlignment {

Eigen::Affine3d VectorToAffine3dxyez(const std::vector<double>& vek){
  assert(vek.size()==3);
  return VectorToAffine3dxyez(vek[0], vek[1], vek[2]);
}

Eigen::Affine3d VectorToAffine3dxyez(double x, double y, double theta) {

    return Eigen::Translation<double, 3>(x,y,0) *
    Eigen::AngleAxis<double>(0, Eigen::Vector3d::UnitX()) *
    Eigen::AngleAxis<double>(0, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxis<double>(theta, Eigen::Vector3d::UnitZ());
}


void PublishCloud(const std::string& topic, pcl::PointCloud<pcl::PointXYZ>& cld){
  static std::map<std::string, rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr> pubs;
  auto it = pubs.find(topic);
  if (it == pubs.end()){
    // ROS1 used a private node name "~"; in ROS2 there is no private-name shorthand.
    // Create a dedicated node for publishing instead.
    auto nh = rclcpp::Node::make_shared("pcl_publisher");
    pubs[topic] =  nh->create_publisher<sensor_msgs::msg::PointCloud2>(topic,100);
    it = pubs.find(topic);
  }
  sensor_msgs::msg::PointCloud2 cld_msg;
  pcl::toROSMsg(cld, cld_msg);
  it->second->publish(cld_msg);
}

pcl::PointCloud<pcl::PointXY>::Ptr pcl3dto2d(const pcl::PointCloud<pcl::PointXYZI>::Ptr& input, std::vector<double>& intensity){
  pcl::PointCloud<pcl::PointXY>::Ptr output = pcl::PointCloud<pcl::PointXY>::Ptr(new pcl::PointCloud<pcl::PointXY>());
  output->resize(input->size());
  intensity.resize(input->size());
  assert(input !=NULL);
  int index = 0;
  for (auto && p : input->points) {
    output->points[index].x = p.x;
    output->points[index].y = p.y;
    intensity[index++] = p.intensity;
  }
  return output;
}

const std::string Vec2String(const std::vector<std::string>& vec){

    if (vec.empty())
        return "";
    std::ostringstream oss;
    for(size_t i=0 ; i < vec.size()-1 ; i++)
        oss << vec[i] << ",";
    oss << vec.back();
    return oss.str();
}
void NormalizeIntensity(pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud, double imin){

double imax = cloud->points.front().intensity;
for(auto&& p : cloud->points)
    imax = std::max(imax, (double)p.intensity);

for(auto&& p : cloud    ->points)
    p.intensity = (p.intensity - imin)/(imax-imin);

}

}


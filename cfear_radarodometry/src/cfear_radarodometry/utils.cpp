#include "cfear_radarodometry/utils.h"
namespace CFEAR_Radarodometry {

typedef std::tuple<double, double, pcl::PointXYZI> PointAIXYZ;
bool sortGreater(const PointAIXYZ& a,
                 const PointAIXYZ& b)
{
  return (std::get<0>(a) > std::get<0>(b));
}

void Compensate(pcl::PointCloud<pcl::PointXYZI>& cloud, const std::vector<double>& mot, bool ccw){
  const double beta = 76.5e9 / 1.6e12; // (21) Do We Need to Compensate for Motion Distortion  and Doppler Effects in Spinning Radar Navigation?
  const double dt = 1.0 / 4.0;
  const double vel_x = mot[0]/dt;
  const double vel_y = mot[1]/dt;
  for ( int i=0; i<cloud.size();i++) {
    pcl::PointXYZI p = cloud.points[i];
    double d = GetRelTimeStamp(p.x, p.y, ccw);
    const double phi = atan2(p.y, p.x);
    const int chirp_direction = (static_cast<int>(phi / (M_PI / 200)) % 2 == 0) ? 1 : -1;
    //const double dr = chirp_direction * beta * (vel_x * cos(phi) + vel_y * sin(phi));
    const double dr = beta * (vel_x * cos(phi) + vel_y * sin(phi));
    Eigen::Vector2d peig(p.x + dr * std::cos(phi), p.y + dr * std::sin(phi));
    //Eigen::Vector2d peig(p.x, p.y);
    Eigen::Matrix2d R = getScaledRotationMatrix(mot, d).block<2,2>(0,0);
    Eigen::Vector2d t = getScaledTranslationVector(mot, d).block<2,1>(0,0);
    Eigen::Vector2d peig_transformed = R*peig + t;
    cloud.points[i].x = peig_transformed(0,0);
    cloud.points[i].y = peig_transformed(1,0);
  }
}

void Compensate(pcl::PointCloud<pcl::PointXYZI>& cloud, const Eigen::Affine3d& Tmotion, bool ccw){
  std::vector<double> mot;
  CFEAR_Radarodometry::Affine3dToVectorXYeZ(Tmotion, mot);
  Compensate(cloud, mot, ccw);
}

void Affine3dToVectorXYeZ(const Eigen::Affine3d& T, std::vector<double>& par) {
  if(par.size()!=3)
    par.resize(3,0);
  par[0] = T.translation()(0);
  par[1] = T.translation()(1);
  Eigen::Vector3d eul = T.linear().eulerAngles(0,1,2);
  par[2] = eul(2);
}

void Affine3dToEigVectorXYeZ(const Eigen::Affine3d& T, Eigen::Vector3d& par) {
  Eigen::Vector3d eul = T.linear().eulerAngles(0,1,2);
  par << T.translation()(0), T.translation()(1), eul(2);
}

Eigen::Matrix3d getScaledRotationMatrix(const std::vector<double>& parameters, double factor)
{
  Eigen::Matrix3d rotation_matrix;
  const double s_1 = ceres::sin(factor*parameters[2]);
  const double c_1 = ceres::cos(factor*parameters[2]);
  rotation_matrix <<
      c_1,     -s_1,     0.0,
      s_1,     c_1,      0.0,
      0.0,     0.0,      1.0;
  return rotation_matrix;
}

Eigen::Vector3d getScaledTranslationVector(const std::vector<double>& parameters, double factor){
  Eigen::Vector3d vek;
  vek << factor*parameters[0], factor*parameters[1], 0.0;
  return vek;
}

std::string Join( const std::map<std::string,std::string>& str_map, const bool first){
  std::string str = "";
  if(str_map.empty())
    return str;
  else if(str_map.size() == 1)
    return str_map.begin()->first;
  for(auto itr = str_map.begin() ; itr != str_map.end() ; itr++){
    str +=  first ? itr->first : itr->second;
    if( std::next(itr) != str_map.end())
      str += ",";
  }
  return str;
}
}

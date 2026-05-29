#include "cfear_radarodometry/pointnormal.h"
namespace CFEAR_Radarodometry {

std::map<std::string,rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr> MapPointNormal::pubs;
double MapPointNormal::downsample_factor = 1;

cell::cell(const pcl::PointCloud<pcl::PointXYZI>::Ptr input, const std::vector<int>& pointIdxNKNSearch, const bool weight_intensity, const Eigen::Vector2d& origin) : Nsamples_(pointIdxNKNSearch.size()) {
  // Compute Covariance
  Eigen::Vector2d tot(0, 0);
  Eigen::MatrixXd w(Nsamples_, 1);
  Eigen::MatrixXd x(Nsamples_, 2);

  for(size_t i=0 ; i<Nsamples_ ; i++){ // build sample and weight block
    x.block<1,2>(i,0) = Eigen::Vector2d(input->points[pointIdxNKNSearch[i]].x, input->points[pointIdxNKNSearch[i]].y);
    w(i,0) = weight_intensity ? std::max(input->points[pointIdxNKNSearch[i]].intensity-60.0,0.0) : 1.0;
  }

  sum_intensity_ = w.sum();
  avg_intensity_ = sum_intensity_/static_cast<double>(Nsamples_);

  w = w/sum_intensity_; // normalize sum = 1.0

  for(Eigen::Index i=0 ; i<Nsamples_ ; i++) // calculate mean by weighting, w sums to one, no need to normalize after
    u_.block<2,1>(0,0) += w(i,0)*x.block<1,2>(i,0).transpose();

  for(Eigen::Index i=0 ; i<Nsamples_ ; i++) // subtract mean
    x.block<1,2>(i,0) = x.block<1,2>(i,0) - u_.block<2,1>(0,0).transpose(); //

  Eigen::MatrixXd x_weighted(x.rows(),x.cols()); // Weighted
  for(int i = 0; i < x.rows() ; i++)
    x_weighted.block<1,2>(i,0) = w(i,0)*x.block<1,2>(i,0);

  cov_ = x.transpose()*x_weighted; // weighted

  valid_ = ComputeNormal(origin);
}
bool cell::ComputeNormal(const Eigen::Vector2d& origin)
{
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es(cov_);
  es.compute(cov_);

  snormal_ = es.eigenvectors().col(0);
  orth_normal = es.eigenvectors().col(1);
  lambda_min = es.eigenvalues()[0];
  lambda_max =  es.eigenvalues()[1];

  const double condition_number = fabs(lambda_max/lambda_min);
  const double determinant = lambda_max*lambda_min;
  const double det_tolerance = 0.00001;
  const bool cov_reasonable = (condition_number <= 10000) && (determinant > det_tolerance) && lambda_min > 0 && lambda_max > 0; // one side is not unproportionally larger than the other and matrix is positive semidefinite
  scale_ = log(1.0 + condition_number/2 ); //Used for visualization - ranges from 0.1

  Eigen::Vector2d Po_u = origin - u_;
  if(snormal_.dot(Po_u)<0)
    snormal_ = - snormal_;
  return cov_reasonable;
}

MapPointNormal::MapPointNormal(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cld, float radius, const Eigen::Vector2d& origin, const bool weight_intensity, const bool raw) : weight_intensity_(weight_intensity)  {

  input_ = cld;
  downsampled_ = pcl::PointCloud<pcl::PointXY>::Ptr(new pcl::PointCloud<pcl::PointXY>());

  radius_ = radius;
  if(input_->size()==0){
    std::cout<<"error, cloud empty"<<std::endl;
    exit(0);
  }
  if(raw){
    for(auto && p : input_->points){
      Eigen::Vector2d u(p.x,p.y);
      cells.push_back(cell::GetIdentityCell(u,p.intensity));
    }
  }
  else
    ComputeNormals(origin);

  ComputeHashMapFromCells();
  CFEAR_Radarodometry::timing.Document("Surface points",cells.size());

}
MapPointNormal::MapPointNormal(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cld, float radius, std::vector<cell>& cell_orig, const Eigen::Affine3d& T){

  input_ = pcl::PointCloud<pcl::PointXYZI>::Ptr(new pcl::PointCloud<pcl::PointXYZI>());
  downsampled_ = pcl::PointCloud<pcl::PointXY>::Ptr(new pcl::PointCloud<pcl::PointXY>());
  radius_ = radius;
  pcl::transformPointCloud(*cld, *input_, T); // transform to new reference frame

  const Eigen::Affine2d T2d = Eigen::Translation2d(T.translation().topRows<2>()) *
      T.linear().topLeftCorner<2,2>();
  for(auto&& c : cell_orig)
    cells.push_back( c.TransformCopy(T2d) );

  for(auto && c : cells){
    pcl::PointXY pxy;
    pxy.x = c.u_(0);
    pxy.y = c.u_(1);
    downsampled_->push_back(pxy);
  }
  hash_cells.AddPoints(downsampled_);
}

void MapPointNormal::ComputeHashMapFromCells(){
  downsampled_->clear();
  for(auto && c : cells){
    pcl::PointXY pxy;
    pxy.x = c.u_(0);
    pxy.y = c.u_(1);
    downsampled_->push_back(pxy);
  }
  hash_cells.AddPoints(downsampled_);
}


std::vector<int> MapPointNormal::GetClosestIdx(const Eigen::Vector2d&  p, double d){

  pcl::PointXY pnt;
  pnt.x = p(0);
  pnt.y = p(1);

  std::vector<int> pointIdxNKNSearchs;
  std::vector<int> sub_index;
  std::vector<float> pointNKNSquaredDistances;
  const auto hash_nn = hash_cells.GetClosestNeighbor(pnt);
  std::vector<int> return_indizes;
  const int ret_idx = std::get<1>(hash_nn);
  if (ret_idx >= 0 && std::get<2>(hash_nn) < d) {
    return_indizes.push_back(ret_idx);
  }
  return return_indizes;
}

void MapPointNormal::ComputeNormals(const Eigen::Vector2d& origin){
  if(input_->size()==0)
    std::cerr<<"cloud size error"<<std::endl;

  pcl::search::KdTree<pcl::PointXYZI> kdt_input;
  pcl::PointCloud<pcl::PointXYZI> cell_sample_means;

  input_->width = input_->points.size();
  input_->height = 1;
  kdt_input.setInputCloud(input_);

  pcl::VoxelGrid<pcl::PointXYZI> sor; //downsample
  sor.setInputCloud (input_);
  sor.setLeafSize (radius_/downsample_factor, radius_/downsample_factor, radius_/downsample_factor);
  sor.filter (cell_sample_means);
  if(cell_sample_means.size()<3)
    std::cerr<<"Error, downsampeld cloud empty"<<std::endl;

  std::vector<int> pointIdxNKNSearch;
  std::vector<float> pointNKNSquaredDistance;
  for(int i=0;i<cell_sample_means.size();i++){
    pointIdxNKNSearch.clear();
    pointNKNSquaredDistance.clear();
    pcl::PointXYZI pnt = cell_sample_means.points[i];

    if ( kdt_input.radiusSearchT (pnt, radius_, pointIdxNKNSearch, pointNKNSquaredDistance) >=6 ){
      cell c = cell(input_, pointIdxNKNSearch, weight_intensity_, origin);
      bool cell_identical = false;
      std::for_each(cells.begin(), cells.end(), [&](const cell& existing_cell) {
        if (existing_cell.u_.isApprox(c.u_) && existing_cell.snormal_.isApprox(c.snormal_) && existing_cell.cov_.isApprox(c.cov_)) {
          cell_identical = true;
        }
      });
      if(c.valid_ && !cell_identical) {
        cells.push_back(c);
      }
    }
  }
}

std::vector<cell> MapPointNormal::TransformCells(const Eigen::Affine3d& T){
  std::vector<cell> transformed;
  const Eigen::Affine2d T2d = Eigen::Translation2d(T.translation().topRows<2>()) *
      T.linear().topLeftCorner<2,2>();
  for(auto && c : cells){
    cell ct = c.TransformCopy(T2d);
    transformed.push_back(ct);
  }
  return transformed;
}

visualization_msgs::msg::Marker DefaultMarker( const rclcpp::Time& time, const std::string& frame){
  visualization_msgs::msg::Marker marker;

  marker.header.frame_id = frame;
  marker.header.stamp = time;

  marker.ns = "point_cloud";
  marker.id = 0;

  marker.type = visualization_msgs::msg::Marker::ARROW;
  marker.lifetime = rclcpp::Duration(0, 0);

  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.color.a = 1.0; // Don't forget to set the alpha!
  marker.color.r = 1.0;
  marker.color.g = 0.0;
  marker.color.b = 0.0;
  marker.scale.x = 0.1;
  marker.scale.y = 0.2;

  return marker;
}
void intToRGB(const int value,float& red,float& green, float& blue) {
  uint8_t color = value%255;

  // so you take 2 bits and multiply by 64 to possibly have intensities: 0, 64, 128, 192
  red = (((color & 0xC0) >> 6) * 64)/255.0;
  green = (((color & 0x30) >> 4) * 64)/255.0;
  blue = (((color & 0x0C) >> 2) * 64)/255.0;
}


visualization_msgs::msg::MarkerArray Cells2Markers(std::vector<cell>& cells, const rclcpp::Time& time, const std::string& frame, int val){
  visualization_msgs::msg::MarkerArray marr;
  visualization_msgs::msg::Marker m = DefaultMarker(time, frame);

  if(val==-1){ //Red
    m.color.r = 1;
    m.color.g = 0;
    m.color.b = 0;
    m.color.a = 1;
  }
  else if(val==-2){//blue
    m.color.r = 0;
    m.color.g = 0;
    m.color.b = 1;
    m.color.a = 1;
  }
  else if(val==-3){//Red
    m.color.r = 1;
    m.color.g = 0;
    m.color.b = 0;
    m.color.a = 1;
  }
  else if(val==-4){//green
    m.color.r = 0;
    m.color.g = 1;
    m.color.b = 0;
    m.color.a = 1;
  }
  else
    intToRGB(val, m.color.r, m.color.g, m.color.b);

  for(int i=0 ; i<cells.size() ; i++){
    m.points.clear();

    Eigen::Vector2d u = cells[i].u_;
    double d = cells[i].scale_;
    Eigen::Vector2d end = u + cells[i].snormal_*d;
    geometry_msgs::msg::Point p;
    p.x = u(0);
    p.y = u(1);
    p.z = 0;
    m.points.push_back(p);
    p.x = end(0);
    p.y = end(1);
    p.z = 0;
    m.points.push_back(p);
    m.id = i;
    m.ns = "normal";
    m.pose.orientation.w = 1;
    m.pose.orientation.z = 0;
    m.pose.orientation.y = 0;
    m.pose.orientation.x = 0;
    marr.markers.push_back(m);
  }
  return marr;
}

cell cell::TransformCopy(const Eigen::Affine2d& T){
  const Eigen::Matrix2d R = T.linear();
  const Eigen::Matrix2d C = R*T*cov_*R.transpose();
  const Eigen::Vector2d N = R*snormal_;
  const Eigen::Vector2d N_orth = R*orth_normal;
  const Eigen::Vector2d U = T*u_;
  cell c(*this);
  c.u_ = U;
  c.cov_ = C;
  c.snormal_ = N;
  c.orth_normal = N_orth;

  return c;
}

void MapPointNormal::PublishMap(const std::string& topic, MapNormalPtr map, const Eigen::Affine3d& T, const std::string& frame_id, const int value, float alpha){
  if(map==NULL)
    return;

  auto it = MapPointNormal::pubs.find(topic);
  if (it == pubs.end()){
    rclcpp::Node::SharedPtr nh = std::make_shared<rclcpp::Node>("point_normal_publisher_node");
    pubs[topic] =  nh->create_publisher<visualization_msgs::msg::MarkerArray>(topic,100);
    it = MapPointNormal::pubs.find(topic);
  }
  visualization_msgs::msg::Marker m; //= DefaultMarker(rclcpp::Time::now(), frame_id);
  m.action = visualization_msgs::msg::Marker::DELETEALL;
  visualization_msgs::msg::MarkerArray marr_delete;
  marr_delete.markers.push_back(m);
  it->second->publish(marr_delete);
  std::vector<cell> cells = map->TransformCells(T);

  visualization_msgs::msg::MarkerArray marr = Cells2Markers(cells, rclcpp::Clock(RCL_ROS_TIME).now(), frame_id, value);
  it->second->publish(marr);
  visualization_msgs::msg::MarkerArray marr_text(marr);
  for(size_t i = 0; i<cells.size() ; i++){
    marr_text.markers[i].ns = "debug";

    const std::string n_pnts = std::to_string(map->GetCell(i).Nsamples_);
    const std::string planarity = std::to_string(map->GetCell(i).GetPlanarity());
    const std::string avg_i = std::to_string(map->GetCell(i).avg_intensity_);

    marr_text.markers[i].text = "n="+ n_pnts + "\ni=" + avg_i + "\np=" + planarity;
    marr_text.markers[i].type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    marr_text.markers[i].pose.position.z = 2.0;
    marr_text.markers[i].scale.z = 0.2;
    marr_text.markers[i].pose.position.x = cells[i].u_(0);
    marr_text.markers[i].pose.position.y = cells[i].u_(1);
  }
  it->second->publish(marr_text);

}

}

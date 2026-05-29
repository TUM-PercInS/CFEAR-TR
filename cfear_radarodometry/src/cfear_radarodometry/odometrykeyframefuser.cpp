#include "cfear_radarodometry/odometrykeyframefuser.h"
#include <Eigen/Dense>
#include <Eigen/Eigenvalues>

namespace CFEAR_Radarodometry {

OdometryKeyframeFuser::OdometryKeyframeFuser(const Parameters& pars, const rclcpp::Node::SharedPtr& nh, const bool disable_callback, const bool load_parameters_from_ros) : par(pars), nh_(nh), Tbr(*nh_) {
  if (load_parameters_from_ros)
    par.getParametersFromRos(nh_);
  std::cout << "odometry parameters:\n" << par.ToString() << std::endl;
  //radar_reg =
  radar_reg = std::shared_ptr<CFEAR_Radarodometry::n_scan_normal_reg>(new n_scan_normal_reg(nh_,
                                                                                            Str2Cost(par.cost_type),
                                                                                            Str2loss(par.loss_type_),
                                                                                            par.loss_limit_,
                                                                                            par.weight_opt,
                                                                                            par.res));

  radar_reg->SetD2dPar(par.covar_scale_,par.regularization_);
  radar_reg->SetLocalizationWindowSize(par.localization_window_size);
  radar_reg->SetMode(reg_mode::incremental_last_to_previous);

  Tprev_fused = Eigen::Affine3d::Identity();
  Tcurrent = Eigen::Affine3d::Identity();
  cov_current = Covariance::Identity();
  T_prev = Eigen::Affine3d::Identity();
  Tmot = Eigen::Affine3d::Identity();

  pose_current_publisher = nh_->create_publisher<nav_msgs::msg::Odometry>(par.odom_latest_topic,50);
  pose_keyframe_publisher = nh_->create_publisher<nav_msgs::msg::Odometry>(par.odom_keyframe_topic,50);
  pubsrc_cloud_latest = nh_->create_publisher<sensor_msgs::msg::PointCloud2>(par.scan_registered_latest_topic, 1000);
  pub_cloud_keyframe = nh_->create_publisher<sensor_msgs::msg::PointCloud2>(par.scan_registered_keyframe_topic, 1000);

  if(!disable_callback) {
    std::cout<<"subscribe<sensor_msgs::PointCloud2>("<<par.input_points_topic<<")"<<std::endl;
    pointcloud_callback = nh_->create_subscription<sensor_msgs::msg::PointCloud2>(
      par.input_points_topic, 1000,
      [this](const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg){
        this->pointcloudCallback(msg);
    });
  }
  else
    std::cout<<"callback disabled"<<std::endl;
}

bool OdometryKeyframeFuser::KeyFrameBasedFuse(const Eigen::Affine3d& diff, bool use_keyframe, double min_keyframe_dist, double min_keyframe_rot_deg){

  if(!use_keyframe)
    return true;
  Eigen::Vector3d Tmotion_euler = diff.rotation().eulerAngles(0,1,2);
  CFEAR_Radarodometry::normalizeEulerAngles(Tmotion_euler);
  bool fuse_frame = false;
  if(diff.translation().norm()>min_keyframe_dist || Tmotion_euler.norm()>(min_keyframe_rot_deg*M_PI/180.0))
    fuse_frame = true;
  return fuse_frame;
}

bool OdometryKeyframeFuser::AccelerationVelocitySanityCheck(const Eigen::Affine3d& Tmot_prev, const Eigen::Affine3d& Tmot_curr) {
  const double dt = 0.25 ; // 4Hz
  const double vel_limit = 200; // m/s
  const double acc_limit = 200; // m/s
  const double vel = (Tmot_curr.translation()/dt).norm();
  const double acc = ((Tmot_curr.translation() - Tmot_prev.translation())/(dt*dt)).norm();

  if(acc>acc_limit){
    std::cout<<"acceleration exceeds limit"<<acc<<" > "<<acc_limit<<std::endl;
    return false;
  }
  else if(vel>vel_limit){
    std::cout<<"velocity exceeds limit"<<vel<<" > "<<vel_limit<<std::endl;
    return false;
  }
  else return true;

}

nav_msgs::msg::Odometry OdometryKeyframeFuser::FormatOdomMsg(const Eigen::Affine3d& T, const rclcpp::Time& t, Matrix6d& Cov){
  nav_msgs::msg::Odometry odom_msg;

  Eigen::MatrixXd cov_1_36(Cov);
  cov_1_36.resize(1,36);
  for(int i=0;i<36;i++){
    odom_msg.pose.covariance[i] = cov_1_36.data()[i];
  }

  odom_msg.header.stamp = t;
  odom_msg.header.frame_id = par.odometry_link_id;
  odom_msg.child_frame_id = "sensor";
  odom_msg.pose.pose = tf2::toMsg(T);
  return odom_msg;
}
sensor_msgs::msg::PointCloud2::SharedPtr OdometryKeyframeFuser::FormatScanMsg(pcl::PointCloud<pcl::PointXYZI>& cloud_in, Eigen::Affine3d& T){
  pcl::PointCloud<pcl::PointXYZI> cloud_out;
  pcl::transformPointCloud(cloud_in, cloud_out, T);
  auto msg_ptr = std::make_shared<sensor_msgs::msg::PointCloud2>();
  pcl::toROSMsg(cloud_out, *msg_ptr);
  msg_ptr->header.frame_id = par.odometry_link_id;
  return msg_ptr;
}

void OdometryKeyframeFuser::processFrame(pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud, pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud_peaks, const rclcpp::Time& t) {

  auto t0 = std::chrono::system_clock::now();;
  Eigen::Affine3d TprevMot(Tmot);
 
  if(par.compensate){
    Compensate(*cloud, TprevMot, par.radar_ccw);
    Compensate(*cloud_peaks, TprevMot, par.radar_ccw);
  }


  std::vector<Matrix6d> cov_vek_odom, cov_vek;
  std::vector<CFEAR_Radarodometry::MapNormalPtr> scans_vek_odom, scans_vek;
  std::vector<Eigen::Affine3d> T_vek_odom, T_vek;
  auto t1 = std::chrono::system_clock::now();;

  CFEAR_Radarodometry::MapNormalPtr Pcurrent = CFEAR_Radarodometry::MapNormalPtr(new MapPointNormal(cloud, par.res, Eigen::Vector2d(0,0), par.weight_intensity_, par.use_raw_pointcloud));

  auto t2 = std::chrono::system_clock::now();;
  Eigen::Affine3d Tguess;
  if(par.use_guess)
    Tguess = T_prev*TprevMot;
  else
    Tguess = T_prev;


  if(keyframes_.empty()){
    scan_ = RadarScan(Tcurrent, Eigen::Affine3d::Identity(), cloud_peaks, cloud, Pcurrent, t);
    last_scan_ = scan_;
    AddToGraph(keyframes_, scan_, Eigen::Matrix<double,6,6>::Identity());
    updated = true;
    AddToReference(keyframes_, scan_, par.submap_scan_size);
    return;
  }
  FormatScans(keyframes_, Pcurrent, Tguess, cov_vek, scans_vek, T_vek, reference_graph_, reference_graph_id_, par.localization_window_size);


  bool success = true;
  if(!par.disable_registration) {
    bool success = radar_reg->Register(scans_vek, T_vek, cov_vek, par.soft_constraint);
  }

  auto t3 = std::chrono::system_clock::now();;

  if(success==false){
    std::cout<<"registration failure"<<radar_reg->summary_.FullReport()<<std::endl;
    exit(0);
  }

  Tcurrent = T_vek.back();
  cov_current = cov_vek.back();
  Eigen::Affine3d Tmot_current = T_prev.inverse()*Tcurrent;
  if(!AccelerationVelocitySanityCheck(Tmot, Tmot_current))
    Tcurrent = Tguess; //Insane acceleration and speed, lets use the guess.
  Tmot = T_prev.inverse()*Tcurrent;

  MapPointNormal::PublishMap("/current_normals", Pcurrent, Tcurrent, par.odometry_link_id,-1,0.5);
  auto cld_latest = FormatScanMsg(*cloud, Tcurrent);
  nav_msgs::msg::Odometry msg_current = FormatOdomMsg(Tcurrent, t, cov_current);
  pubsrc_cloud_latest->publish(*cld_latest);
  pose_current_publisher->publish(msg_current);
  if(par.publish_tf_){
    auto stamped_transform = tf2::eigenToTransform(Tcurrent);
    stamped_transform.header.stamp = msg_current.header.stamp;
    stamped_transform.header.frame_id = par.odometry_link_id;
    stamped_transform.child_frame_id = "radar_link";
    Tbr.sendTransform(stamped_transform);
  }

  const Eigen::Affine3d Tkeydiff = keyframes_.back().GetPose().inverse()*Tcurrent;
  bool fuse = KeyFrameBasedFuse(Tkeydiff, par.use_keyframe, par.min_keyframe_dist_, par.min_keyframe_rot_deg_);

  if(success && fuse){
    distance_traveled += Tkeydiff.translation().norm();
    Tprev_fused = Tcurrent;
    auto cld_keyframe = FormatScanMsg(*cloud, Tcurrent);
    nav_msgs::msg::Odometry msg_keyframe = FormatOdomMsg(Tcurrent, t, cov_vek.back());
    pub_cloud_keyframe->publish(*cld_keyframe);
    pose_keyframe_publisher->publish(msg_keyframe);

    frame_nr_++;
    scan_ = RadarScan(Tcurrent, TprevMot, cloud_peaks, cloud, Pcurrent, t);
    AddToGraph(keyframes_, scan_, cov_current);
    AddToReference(keyframes_,scan_, par.submap_scan_size);
    updated = true;

  }
  auto t4 = std::chrono::system_clock::now();;
  CFEAR_Radarodometry::timing.Document("compensate", ToMs(t1-t0));
  CFEAR_Radarodometry::timing.Document("build_normals", ToMs(t2-t1));
  CFEAR_Radarodometry::timing.Document("register", ToMs(t3-t2));
  CFEAR_Radarodometry::timing.Document("publish_etc", ToMs(t4-t3));
  T_prev = Tcurrent;
  last_scan_ = RadarScan(Tcurrent, TprevMot, cloud_peaks, cloud, Pcurrent, t, false);

}

void OdometryKeyframeFuser::pointcloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg_in){
  updated = false;
  auto t1 = std::chrono::system_clock::now();;
  pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>());
  pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_peaks(new pcl::PointCloud<pcl::PointXYZI>());
  pcl::fromROSMsg (*msg_in, *cloud);
  pcl_conversions::toPCL(msg_in->header.stamp, cloud->header.stamp);
  this->processFrame(cloud, cloud_peaks, msg_in->header.stamp);
  nr_callbacks_++;
  auto t2 = std::chrono::system_clock::now();;
  CFEAR_Radarodometry::timing.Document("Registration-full",CFEAR_Radarodometry::ToMs(t2-t1));
}

void OdometryKeyframeFuser::pointcloudCallback(pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud_filtered,  pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud_filtered_peaks,  Eigen::Affine3d &Tcurr, const rclcpp::Time& t, Covariance &cov_curr){
    auto t1 = std::chrono::system_clock::now();;
    updated = false;
    this->processFrame(cloud_filtered, cloud_filtered_peaks, t);
    nr_callbacks_++;
    Tcurr = Tcurrent;
    auto t2 = std::chrono::system_clock::now();;
    CFEAR_Radarodometry::timing.Document("Registration",CFEAR_Radarodometry::ToMs(t2-t1));
    cov_curr = cov_current;
}

void OdometryKeyframeFuser::AddToGraph(PoseScanVector& reference, RadarScan& scan,  const Eigen::Matrix<double,6,6>& Cov){
  if(frame_nr_ == 0){
    graph_.push_back(std::make_pair(scan,std::vector<Constraint3d>()));
  }
  else{
    std::vector<Constraint3d> constraints;
    for(auto itr = reference.rbegin() ; itr!=reference.rend() ; itr++){
      const Eigen::Affine3d Tfrom = scan.GetPose();
      const Eigen::Affine3d Tto = itr->GetPose();
      Eigen::Affine3d Tdiff = Tfrom.inverse()*Tto;
      Eigen::Matrix<double,6,6> C = Cov;
      C.block<3,3>(0,0) = Tfrom.inverse().rotation()*Cov.block<3,3>(0,0)*Tfrom.inverse().rotation().transpose(); //Change frame to Tprev
      constraints.push_back({scan.idx_, itr->idx_, PoseEigToCeres(Tdiff), C.inverse(), ConstraintType::odometry, std::map<std::string,double>(), ""});
      break;
    }
    graph_.push_back(std::make_pair(scan, constraints));
  }
}
void OdometryKeyframeFuser::AddGroundTruth(poseStampedVector& gt_vek){
  std::map<unsigned long,Pose3d> stamp_map;
  for (auto && gt : gt_vek ){ // construct map of ground truth poses
    stamp_map[gt.t.nanoseconds()] = PoseEigToCeres(gt.pose);
  }

  for (auto itr = graph_.begin() ; itr != graph_.end() ; itr++) { // for each pose, add to ground truth
    if(stamp_map.find( itr->first.stamp_) != stamp_map.end()){ // if estimated exist in ground truth map
      itr->first.Tgt = stamp_map[itr->first.stamp_]; // add ground truth pose;
      itr->first.has_Tgt_ = true;
    }
  }
}

void OdometryKeyframeFuser::SaveGraph(const std::string& path){
  if(par.store_graph)
    CFEAR_Radarodometry::SaveSimpleGraph(path, graph_);
}

void AddToReference(PoseScanVector& reference, RadarScan& scan, size_t submap_scan_size){

  reference.push_back(scan);
  if(reference.size() > submap_scan_size){
    reference.erase(reference.begin());
  }
}

void FormatScans(const PoseScanVector& reference,
                 const CFEAR_Radarodometry::MapNormalPtr& Pcurrent,
                 const Eigen::Affine3d& Tcurrent,
                 std::vector<Matrix6d>& cov_vek,
                 std::vector<MapNormalPtr>& scans_vek,
                 std::vector<Eigen::Affine3d>& T_vek,
                 const simple_graph& reference_graph,
                 const int reference_graph_id,
                 const int localization_window_size
                 ){

  for (int i=0;i<reference.size();i++) {
    cov_vek.push_back(Identity66);
    scans_vek.push_back(reference[i].cloud_normal_);
    T_vek.push_back(reference[i].GetPose());
  }
  if (reference_graph.size() > 0) {
    int start_idx = std::max(static_cast<int>(reference_graph_id - std::floor(static_cast<double>(localization_window_size) / 2.0)), int(0));
    for (int i = start_idx; i < start_idx + localization_window_size; i++) {
      if (i >= reference_graph.size()) continue;
      cov_vek.push_back(Identity66);
      scans_vek.push_back(reference_graph[i].first.cloud_normal_);
      T_vek.push_back(reference_graph[i].first.GetPose());
    }
  }
  cov_vek.push_back(Identity66);
  scans_vek.push_back(Pcurrent);
  T_vek.push_back(Tcurrent);
}

void FormatScansOdometry(const PoseScanVector& reference,
                 const CFEAR_Radarodometry::MapNormalPtr& Pcurrent,
                 const Eigen::Affine3d& Tcurrent,
                 std::vector<Matrix6d>& cov_vek,
                 std::vector<MapNormalPtr>& scans_vek,
                 std::vector<Eigen::Affine3d>& T_vek
                 ){

  for (int i=0;i<reference.size();i++) {
    cov_vek.push_back(Identity66);
    scans_vek.push_back(reference[i].cloud_normal_);
    T_vek.push_back(reference[i].GetPose());
  }
  cov_vek.push_back(Identity66);
  scans_vek.push_back(Pcurrent);
  T_vek.push_back(Tcurrent);
}

void FormatScansLocalization(const CFEAR_Radarodometry::MapNormalPtr& Pcurrent,
                 const Eigen::Affine3d& Tcurrent,
                 std::vector<Matrix6d>& cov_vek,
                 std::vector<MapNormalPtr>& scans_vek,
                 std::vector<Eigen::Affine3d>& T_vek,
                 const simple_graph& reference_graph,
                 const int reference_graph_id,
                 const int localization_window_size
                 ){

  int start_idx = std::max(static_cast<int>(reference_graph_id - std::floor(static_cast<double>(localization_window_size) / 2.0)), int(0));
  for (int i = start_idx; i < start_idx + localization_window_size; i++) {
    if (i >= reference_graph.size()) continue;
    cov_vek.push_back(Identity66);
    scans_vek.push_back(reference_graph[i].first.cloud_normal_);
    T_vek.push_back(reference_graph[i].first.GetPose());
  }
  cov_vek.push_back(Identity66);
  scans_vek.push_back(Pcurrent);
  T_vek.push_back(Tcurrent);
}

}

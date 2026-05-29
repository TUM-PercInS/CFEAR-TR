#include "tbv_slam/localization_visualizer.h"
namespace tbv_slam{

//**************************' PoseGraphVis *******************************/

void LocalizationVis::Parameters::getParametersFromRos(const rclcpp::Node::SharedPtr& nh){
  nh->declare_parameter<std::string>("map_optimized_topic", "map_optimized");
  nh->declare_parameter<std::string>("loop_constraints_topic", "loop_constraints");
  nh->declare_parameter<std::string>("odom_constraints_topic", "odom_constraints");
  nh->declare_parameter<std::string>("constraints_appearance_topic", "candidate_constraints");
  nh->declare_parameter<std::string>("world_frame", "map");
  nh->declare_parameter<int>("T_vis", 2);
  nh->declare_parameter<int>("skip_frames", 1);
  nh->declare_parameter<bool>("disable_odom_constraints", false);
  nh->declare_parameter<bool>("visualize", true);

  optimized_map_topic_ = nh->get_parameter("map_optimized_topic").as_string();
  constraints_loop_topic_ = nh->get_parameter("loop_constraints_topic").as_string();
  constraints_odom_topic_ = nh->get_parameter("odom_constraints_topic").as_string();
  constraints_candidate_topic_ = nh->get_parameter("constraints_appearance_topic").as_string();
  world_frame = nh->get_parameter("world_frame").as_string();
  Tupd = nh->get_parameter("T_vis").as_int();
  skip_frames = nh->get_parameter("skip_frames").as_int();
  disable_odom_constraints_ = nh->get_parameter("disable_odom_constraints").as_bool();
  visualization_enabled_ = nh->get_parameter("visualize").as_bool();
}

LocalizationVis::LocalizationVis(PoseGraphPtr graph, const Parameters& par) : par_(par), nh_(std::make_shared<rclcpp::Node>("localization_visualizer")), Tb(*nh_) {
  vis_clouds = nh_->create_publisher<sensor_msgs::msg::PointCloud2>(par_.optimized_map_topic_, 10);
  vis_gt_clouds = nh_->create_publisher<sensor_msgs::msg::PointCloud2>(par_.optimized_map_topic_+"_gt", 10);
  vis_submap = nh_->create_publisher<sensor_msgs::msg::PointCloud2>("submap", 10);
  vis_scan = nh_->create_publisher<sensor_msgs::msg::PointCloud2>("scan", 10);
  vis_gt = nh_->create_publisher<sensor_msgs::msg::PointCloud2>("gt", 10);
  pub_gt_path = nh_->create_publisher<nav_msgs::msg::Path>("gt_path", 10);
  pub_est_path = nh_->create_publisher<nav_msgs::msg::Path>("est_path", 10);
  pub_ref_path = nh_->create_publisher<nav_msgs::msg::Path>("ref_path", 10);
  graph_ = graph;
  if(par_.threading)
    th = new std::thread(&LocalizationVis::VisualizeThread, this);
}

LocalizationVis::LocalizationVis(simple_graph simple_graph, const Parameters& par) : par_(par), nh_(std::make_shared<rclcpp::Node>("localization_visualizer")), Tb(*nh_) {
  vis_clouds = nh_->create_publisher<sensor_msgs::msg::PointCloud2>(par_.optimized_map_topic_, 10);
  vis_gt_clouds = nh_->create_publisher<sensor_msgs::msg::PointCloud2>(par_.optimized_map_topic_+"_gt", 10);
  vis_submap = nh_->create_publisher<sensor_msgs::msg::PointCloud2>("submap", 10);
  vis_scan = nh_->create_publisher<sensor_msgs::msg::PointCloud2>("scan", 10);
  vis_gt = nh_->create_publisher<sensor_msgs::msg::PointCloud2>("gt", 10);
  pub_gt_path = nh_->create_publisher<nav_msgs::msg::Path>("gt_path", 10);
  pub_est_path = nh_->create_publisher<nav_msgs::msg::Path>("est_path", 10);
  pub_ref_path = nh_->create_publisher<nav_msgs::msg::Path>("ref_path", 10);
  simple_graph_ = simple_graph;
  PoseGraph::Parameters pg_par;
  pg_par.disable_optimization = true; // no optimization for visualization
  
  graph_ = std::make_shared<PoseGraph>(pg_par);
  graph_->AddSimpleGraphUnsafe(simple_graph_);
  CalculateMaps();
  if(par_.threading)
    th = new std::thread(&LocalizationVis::VisualizeThread, this);
}

void LocalizationVis::CalculateMaps() {
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = gt_path_.header.frame_id = par_.world_frame;
  if (!merged_) {
    merged_ = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
    merged_gt_ = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
  } else {
    merged_->clear();
    merged_gt_->clear();
  }
  merged_->header.frame_id = merged_gt_->header.frame_id = par_.world_frame;
  for(auto itr = graph_->GetPoses().begin(); itr != graph_->GetPoses().end(); itr++){
    if(std::distance(graph_->GetPoses().begin(), itr) % par_.skip_frames != 0)
      continue;

    pcl::PointCloud<pcl::PointXYZI> tmp; // Create map
    pcl::transformPointCloud(*itr->second.cloud_peaks_, tmp, itr->second.GetPose());
    *merged_ += tmp;

    if(itr->second.has_Tgt_){ // Create ground truth map
      pcl::PointCloud<pcl::PointXYZI> tmp_gt;
      pcl::transformPointCloud(*itr->second.cloud_peaks_, tmp_gt, PoseCeresToEig(itr->second.Tgt));
      *merged_gt_ += tmp_gt;
    }

    auto T_ref = PoseCeresToEig(itr->second.T);
    ref_poses_.push_back(T_ref);
    if(itr->second.has_Tgt_){
      auto Tgt = PoseCeresToEig(itr->second.Tgt);
      ref_gt_poses_.push_back(Tgt);
    }
  }
  gt_ = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
  gt_->header.frame_id = par_.world_frame;
}


visualization_msgs::msg::Marker LocalizationVis::CreateDefaultMarker(const std::string& ns){
  visualization_msgs::msg::Marker m;
  m.type = visualization_msgs::msg::Marker::ARROW;
  m.header.frame_id = par_.world_frame;
  m.action = visualization_msgs::msg::Marker::ADD;
  m.scale.x = 0.3;
  m.scale.y = m.scale.x*2;
  m.scale.z = 0.5;
  m.color.a = 0.5;
  m.color.r = 1; m.color.g = 0; m.color.b = 0;
  m.ns = ns;
  m.lifetime = rclcpp::Duration(0, 0);
  m.pose.position.x = 0;
  m.pose.position.y = 0;
  m.pose.position.z = 0;
  m.pose.orientation.x = 0;
  m.pose.orientation.x = 0;
  m.pose.orientation.w = 1;
  m.pose.orientation.z = 0;
  return m;
}
visualization_msgs::msg::MarkerArray LocalizationVis::ConstraintsToMarker(ConstraintType ct, ConstraintsHandler& ch,  RadarScanHandler& sh, const std_msgs::msg::ColorRGBA& color, bool absolute, bool ground_truth, const double& z_offset){

  rclcpp::Time t = rclcpp::Clock{RCL_ROS_TIME}.now();
  int id = 0;
  visualization_msgs::msg::MarkerArray marr;

  const std::string c_name = Constraint2String(ct);
  visualization_msgs::msg::Marker m = CreateDefaultMarker(Constraint2String(ct));


  for(auto itr = ch.begin(ct) ; itr != ch.end(ct) ; itr++){

    if(std::distance(ch.begin(ct), itr) % par_.skip_frames != 0)
      continue;
    const Constraint3d c = itr->second;

    Pose3d posefrom = sh.GetScan(itr->second.id_begin).T;
    Pose3d poseto = absolute ? sh.GetScan(itr->second.id_end).T : posefrom*c.t_be;
    if(ground_truth){
      if(sh.GetScan(itr->second.id_begin).has_Tgt_ && sh.GetScan(itr->second.id_end).has_Tgt_){
        Eigen::Affine3d diff = PoseCeresToEig(sh.GetScan(itr->second.id_begin).Tgt).inverse()*PoseCeresToEig(sh.GetScan(itr->second.id_end).Tgt);
        poseto = PoseEigToCeres(PoseCeresToEig(posefrom)*diff);
      }
      else {
        id++;
        continue;
      }
    }

    const Eigen::Vector3d vend = poseto.p;
    geometry_msgs::msg::Point pfrom, pto;
    pfrom = tf2::toMsg(posefrom.p);
    pto = tf2::toMsg(vend);
    pfrom.z = pto.z = z_offset; //adjust height
    m.header.stamp = t;
    m.scale.z = 0.3;
    m.id = id;
    m.ns = c_name + c.info;
    m.color = color;
    m.points.clear();
    m.points.push_back(pfrom);
    m.points.push_back(pto);
    marr.markers.push_back(m);


    id++;
  }
  return marr;
}
void LocalizationVis::PublishConstraints( ConstraintsHandler& ch,  RadarScanHandler& sh){
  std_msgs::msg::ColorRGBA blue, red, green, black;
  blue.a =  1; blue.b =  1; blue.r =  0; blue.g =  0;
  red.a =   1; red.b =   0; red.r =   1; red.g =   0;
  green.a = 1; green.b = 0; green.r = 0; green.g = 1;
  black.a = 1; black.b = 1; black.r = 1; black.g = 1;

  visualization_msgs::msg::MarkerArray text_odom, text_candidate, text_loop;
  visualization_msgs::msg::MarkerArray odom_marr =  ConstraintsToMarker(ConstraintType::odometry, ch, sh, blue, false, false, 0.05);

  visualization_msgs::msg::MarkerArray candidate_marr =  ConstraintsToMarker(ConstraintType::candidate, ch, sh, green, true, false, -0.3);

  visualization_msgs::msg::MarkerArray loop_marr =  ConstraintsToMarker(ConstraintType::loop_appearance, ch, sh, green, false, false, 0.3);

  visualization_msgs::msg::MarkerArray gt_marr =  ConstraintsToMarker(ConstraintType::loop_appearance, ch, sh, red, false, true, 2);

  visualization_msgs::msg::MarkerArray text_marr;

  PublishMarkerArray(par_.constraints_odom_topic_,       odom_marr);
  PublishMarkerArray(par_.constraints_candidate_topic_,  candidate_marr);
  PublishMarkerArray(par_.constraints_loop_topic_,       loop_marr); 
  PublishMarkerArray(par_.constraints_gt_loop_topic_,    gt_marr);

}

void LocalizationVis::ProcessFrame(const int reference_node_id, RadarScan& scan){

  const int min_id = std::max(0, reference_node_id - 3);
  const int max_id = std::min(static_cast<int>(graph_->size()-1), reference_node_id + 3);
  pcl::PointCloud<pcl::PointXYZI>::Ptr submap_tmp(new pcl::PointCloud<pcl::PointXYZI>());
  submap_tmp->header.frame_id = par_.world_frame;
  pcl::PointCloud<pcl::PointXYZI>::Ptr scan_tmp(new pcl::PointCloud<pcl::PointXYZI>());
  scan_tmp->header.frame_id = par_.world_frame;

  for (int id = min_id; id <= max_id; ++id) {
    auto node = graph_->GetPoses().GetScan(id);
    if (node.cloud_peaks_) {
      pcl::PointCloud<pcl::PointXYZI> tmp;
      pcl::transformPointCloud(*node.cloud_peaks_, tmp, node.GetPose());
      *submap_tmp += tmp;
    }
  }
  if (scan.cloud_peaks_) {
    Eigen::Affine3d T = scan.T.GetPose();
    pcl::transformPointCloud(*scan.cloud_peaks_, *scan_tmp, T);
    sensor_msgs::msg::PointCloud2 scan_msg;
    pcl::toROSMsg(*scan_tmp, scan_msg);
    scan_msg.header.frame_id = par_.world_frame;
    vis_scan->publish(scan_msg);
  }
  if (submap_tmp->size() > 0) {
    sensor_msgs::msg::PointCloud2 submap_msg;
    pcl::toROSMsg(*submap_tmp, submap_msg);
    submap_msg.header.frame_id = par_.world_frame;
    vis_submap->publish(submap_msg);
  }

  if (scan.has_Tgt_) {
    Eigen::Affine3d Tgt = PoseCeresToEig(scan.Tgt);
    Eigen::Affine3d T_ref_to_sensor_gt = ref_gt_poses_.at(reference_node_id).inverse() * Tgt;
    Eigen::Affine3d T_gt_vis = ref_poses_.at(reference_node_id) * T_ref_to_sensor_gt;
    geometry_msgs::msg::PoseStamped pose_gt;
    pose_gt.pose = tf2::toMsg(T_gt_vis);
    pose_gt.header.frame_id = par_.world_frame;
    gt_path_.poses.push_back(pose_gt);

    geometry_msgs::msg::PoseStamped pose_est;
    pose_est.pose = tf2::toMsg(scan.T.GetPose());
    pose_est.header.frame_id = ref_path_.header.frame_id = est_path_.header.frame_id = par_.world_frame;
    est_path_.poses.push_back(pose_est);

    geometry_msgs::msg::PoseStamped pose_ref;
    pose_ref.pose = tf2::toMsg(ref_poses_.at(reference_node_id));
    pose_ref.header.frame_id = ref_path_.header.frame_id = par_.world_frame;
    ref_path_.poses.push_back(pose_ref);

    pcl::PointCloud<pcl::PointXYZI> tmp; // Create map
    pcl::transformPointCloud(*scan.cloud_peaks_, tmp, Tgt);
    *gt_ += tmp;
  }
  pub_gt_path->publish(gt_path_);
  pub_est_path->publish(est_path_);
  pub_ref_path->publish(ref_path_);

}

void LocalizationVis::VisualizeThread(){

  rclcpp::Time tprev = rclcpp::Clock{RCL_ROS_TIME}.now();
  rclcpp::Rate r(0.1);
  while (rclcpp::ok() && !despawn_thread_) {
    if (merged_ && merged_gt_) {
      sensor_msgs::msg::PointCloud2 merged_msg, merged_gt_msg;
      pcl::toROSMsg(*merged_, merged_msg);
      pcl::toROSMsg(*merged_gt_, merged_gt_msg);
      merged_msg.header.frame_id = par_.world_frame;
      merged_gt_msg.header.frame_id = par_.world_frame;
      vis_clouds->publish(merged_msg);
      vis_gt_clouds->publish(merged_gt_msg);
    }
    r.sleep();
  }
}

void LocalizationVis::pubTFForPose(const std::vector<Eigen::Affine3d>& pose, const std::vector<std::string>& name, const rclcpp::Time& t)
{
  static tf2_ros::TransformBroadcaster Tbr(*std::make_shared<rclcpp::Node>("visualization_tf2_broadcaster"));
  if (pose.size() != name.size())
    return;
  geometry_msgs::msg::TransformStamped Tf;
  std::vector<geometry_msgs::msg::TransformStamped> trans_vek;

  for(size_t i = 0 ; i < pose.size(); i++){
    Tf = tf2::eigenToTransform(pose[i]);
    Tf.header.stamp = t;
    Tf.header.frame_id = "world";
    Tf.child_frame_id = name[i];
    trans_vek.push_back(Tf);
  }
  Tbr.sendTransform(trans_vek);
}

}

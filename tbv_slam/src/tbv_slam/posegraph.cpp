#include "tbv_slam/posegraph.h"
namespace tbv_slam{



PoseGraph::PoseGraph(PoseGraph::Parameters& par) :  par_(par), nh_(std::make_shared<rclcpp::Node>("posegraph")), eval_manager(par_.eval_manager_par){
  if(par_.online) {
    thread_vec.push_back(new std::thread(&PoseGraph::AddNodeThread, this));
    thread_vec.push_back(new std::thread(&PoseGraph::OptimizerThread, this));
  }
  thread_vec.push_back(new std::thread(&PoseGraph::AddConstraintThread, this));

}

void PoseGraph::AddNodeThSafe(std::pair<RadarScan, std::vector<Constraint3d>>& node_constraint) {
  queue_new_nodes_.enqueue(node_constraint);
}

void PoseGraph::AddSimpleGraphUnsafe(simple_graph& sg){ //Thread safe
  m_graph.lock();
  auto itr = sg.begin();
  while(itr != sg.end()){
    nodes_.Add(itr->first);
    for(auto && c : itr->second)
      constraints_.Add(c);
    itr = sg.erase(itr);
  }
  m_graph.unlock();
}
void PoseGraph::AddConstraintThSafe(const Constraint3d& constraint){
  queue_new_loopconstraints_.enqueue(constraint);
}

void PoseGraph::AddConstraintThread(){
  rclcpp::Rate r(20);
  while (keep_running && rclcpp::ok()) {
    r.sleep();
    while(!queue_new_loopconstraints_.empty()){
      auto constraint = queue_new_loopconstraints_.dequeue(); // wait
      m_graph.lock();
      constraints_.Add(constraint);
      m_graph.unlock();
    }
  }
}

void PoseGraph::AddNodeThread(){
  rclcpp::Rate r(20);
  while (keep_running && rclcpp::ok()) {
    r.sleep();

    while(!queue_new_nodes_.empty()){
      qnode node_and_constraints = queue_new_nodes_.dequeue(); // wait
      m_graph.lock();
      if (node_and_constraints.second.size() > 0) {
        node_and_constraints.first.T = Pose3d(nodes_.GetScan(node_and_constraints.second.front().id_end).GetPose() * node_and_constraints.second.front().t_be.GetPose().inverse());
      }
      nodes_.Add(node_and_constraints.first);

      if(nodes_.size() >= 2)
        traveled_ +=  (std::prev(nodes_.end(),1)->second.T.p - std::prev(nodes_.end(),2)->second.T.p).norm(); // works only with ordered map
      for(auto && c : node_and_constraints.second)
        constraints_.Add(c);
      m_graph.unlock();
    }
  }
}

void PoseGraph::ForceOptimize(){
  if(!par_.disable_optimization){

    while(!InputQueueEmpty())
      usleep(100);

    m_graph.lock();

    auto t0 = std::chrono::system_clock::now();
    if (nodes_.size() > 1) {
      CeresLeastSquares optimizer(constraints_, nodes_, par_.opt_pars.ceres_pars);
      optimizer.Solve();
    }
    auto t1 = std::chrono::system_clock::now();
    CFEAR_Radarodometry::timing.Document("Pose grapgh optimization", CFEAR_Radarodometry::ToMs(t1-t0));
    //OutputGraph();
    m_graph.unlock();
  }
}

void PoseGraph::OptimizerThread(){
  double optimization_rate = 1.0/std::max(par_.Toptimize,0.001);
  std::cout<<"Started optimization at rate :"<<optimization_rate<<std::endl;
  rclcpp::Rate r(optimization_rate);
  while (keep_running && rclcpp::ok()) {
    if(!par_.disable_optimization && ( optimize  )){
      ForceOptimize();
    }
    r.sleep();
  }
}

std::string PoseGraph::ToString() {
  return "nodes: " + std::to_string(nodes_.size()) + ", constraints: " + constraints_.ToString();
}
void PoseGraph::SaveGraphString(const std::string& path){
  std::ofstream myfile;
  myfile.open (path);
  std::cout << "Save: " << nodes_.size() << " nodes to: " << path << std::endl;
  m_graph.lock();
  for(auto itr = nodes_.begin(); itr != nodes_.end(); itr++)
    myfile << itr->second.ToString() << std::endl;
  myfile.close();
  m_graph.unlock();
}

void PoseGraph::OutputGraph(){
  const std::string est_path = par_.est_output_dir+"/00.txt";
  const std::string gt_path = par_.gt_output_dir+"/00.txt";
  std::ofstream estfile(est_path);
  std::ofstream gtfile(gt_path);

  estfile<< std::fixed << std::showpoint;
  gtfile<< std::fixed << std::showpoint;
  bool gt_found = false;
  //assert(m.rows()== 4 && m.cols()==4);
  for(auto itr = nodes_.begin() ; itr != nodes_.end() ; itr++ ){
    if(itr->second.has_Tgt_){
      Eigen::MatrixXd mgt(itr->second.GetPose().matrix());
      Eigen::MatrixXd mest(PoseCeresToEig(itr->second.Tgt).matrix());
      estfile << MatToString(mgt)  << std::endl;
      gtfile  << MatToString(mest) << std::endl;
      gt_found = true;
    }
  }
  // If no ground truth exist at all, save just est
  if(!gt_found){
    for(auto itr = nodes_.begin() ; itr != nodes_.end() ; itr++ ){
      Eigen::MatrixXd mest(itr->second.GetPose().matrix());
      estfile << MatToString(mest)  << std::endl;
    }
  }

  estfile.close();
  gtfile.close();
}

void PoseGraph::Align(){
  int count = 0;
  for(auto itr = nodes_.begin(); itr != nodes_.end(); itr++){
    if (itr->second.has_Tgt_)
      count ++;
  }
  Eigen::MatrixXd mest(count,3), mgt(count,3);
  size_t idx = 0;
  for(auto itr = nodes_.begin(); itr != nodes_.end(); itr++){
    if (itr->second.has_Tgt_) {
      mest.block<1,3>(idx,0) = itr->second.T.p.transpose();
      mgt.block<1,3>(idx++,0) = itr->second.Tgt.p.transpose();
    }
  }
  Eigen::Affine3d Tgtalign = best_fit_transform(mgt,mest).inverse(); // find optimal aligmment
  std::cout << "optimal: " <<Tgtalign.matrix()<<std::endl;
  for(auto&& itr = nodes_.begin(); itr != nodes_.end(); itr++){
      itr->second.T = PoseEigToCeres(Tgtalign*itr->second.GetPose());
  }
  int N = 0;
  double d = 0.0;
  for(auto&& itr = nodes_.begin(); itr != nodes_.end(); itr++){
    if(itr->second.has_Tgt_){
      d += (itr->second.Tgt.p - itr->second.GetPose().translation()).norm();
      N++;
    }
  }
  std::cout << "ATE" << d/(std::max(N,1)) << std::endl;
}
void PoseGraph::SaveGraph(const std::string& path, PoseGraphPtr &graph){
  if(graph==NULL){
    std::cout<<"Nothing to save"<<std::endl;
    return;
  }
  try {
    std::cout<<"Save graph to: "<<path<<std::endl;
    std::ofstream ofs(path);
    boost::archive::binary_oarchive oa(ofs);
    oa << graph;
    ofs.close();
  }catch (std::exception &e) {
  }
}

bool PoseGraph::LoadGraph(const std::string& path, PoseGraphPtr &graph){

  try {
    std::ifstream ifs(path);
    boost::archive::binary_iarchive ia(ifs);
    ia >> graph;
    ifs.close();
    std::cout << "Graph succesfully loaded from: " << path << std::endl;
    std::cout << graph->ToString() << std::endl;

    return true;
  }catch (std::exception &e) {
    std::cerr<<"Graph could not be loaded from: "<<path<<std::endl;
    return false;
  }
}

bool PoseGraph::LoadSimpleGraph(const std::string& path, PoseGraphPtr &graph, PoseGraph::Parameters& par){
  simple_graph sg;
  std::vector<std::tuple<int,int>> asd;
  try{
    CFEAR_Radarodometry::LoadSimpleGraph(path, sg);
    graph = PoseGraphPtr(new PoseGraph(par));
    graph->AddSimpleGraphUnsafe(sg);

    while(!graph->InputQueueEmpty()){
      usleep(100);
    }
    std::cout << "Loaded: " << graph->size() << " nodes" << std::endl;
    return true;
  }
  catch (const std::exception& e) {
    std::cout << "Could not load simple graph" << std::endl;
    exit(0);
  }
  return false;
}


Eigen::Matrix<double, 6, 6> PoseGraph::GetCovariance(unsigned int from, unsigned int to){
  Eigen::Matrix<double, 6, 6> Cov = Eigen::MatrixXd::Zero(6,6);
  Eigen::Matrix<double, 6, 6> Inf = Eigen::MatrixXd::Zero(6,6);
  for(unsigned int i=from;i<to;i++){
    unsigned int from = i, to = i+1;
    Constraint3d c;
    constraints_.FindConstraint(from, to, c);
    Inf += c.information;
  }
  Cov = Inf.inverse();
  return Cov;
}


void PoseGraph::UpdateStatistics(const std::pair<unsigned int,unsigned int> & guess, const Eigen::Affine3d& Tguess, const std::map<std::string,double>& quality, int guess_nr){

  double nearest_loop_distance = 100000;
  double candidate_loop_distance = -1;
  const unsigned int from = guess.first;
  const unsigned int to = guess.second;
  const Eigen::Affine3d Tposefrom = PoseCeresToEig(nodes_.GetScan(from).Tgt);
  const Eigen::Affine3d Tposeto = PoseCeresToEig(nodes_.GetScan(to).Tgt);
  const Eigen::Affine3d Tgt_diff = Tposefrom.inverse()*Tposeto;
  const Eigen::Affine3d Terror = Tguess.inverse()*Tgt_diff;


  Eigen::Affine3d Tclosest = Tposefrom;
  unsigned int close = from;

  if(nodes_.GetScan(from).has_Tgt_){

    if(nodes_.GetScan(to).has_Tgt_){
      candidate_loop_distance = (Tposefrom.translation() - Tposeto.translation()).norm();
    }

    for(auto itr = nodes_.begin() ; itr != nodes_.end() && itr->second.idx_ < from; itr++){ // Search for closest pose before
      double idx_diff = fabs((double)from - (double)itr->second.idx_);
      if(itr->second.idx_ != from && idx_diff  > 10 && itr->second.has_Tgt_){ //
        const Eigen::Affine3d Tsearch = PoseCeresToEig(itr->second.Tgt);
        const double distance = (Tposefrom.translation() - Tsearch.translation()).norm();
        if(distance < nearest_loop_distance){
          nearest_loop_distance  = distance;
          Tclosest = Tsearch;
          close = std::distance(nodes_.begin(),itr);
        }
      }
    }
  }
  const bool loop_exist = nearest_loop_distance < 10;
  eval_manager.updateResults(Tposefrom, Tposeto, Tclosest, Terror, nearest_loop_distance, candidate_loop_distance, quality, from, to, close, guess_nr);
}

//**************************' PoseGraphVis *******************************/

void PoseGraphVis::Parameters::getParametersFromRos(const rclcpp::Node::SharedPtr& nh){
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

PoseGraphVis::PoseGraphVis(PoseGraphPtr graph, const Parameters& par) : par_(par), nh_(std::make_shared<rclcpp::Node>("posegraph_vis")), Tb(*nh_) {
  vis_clouds = nh_->create_publisher<sensor_msgs::msg::PointCloud2>(par_.optimized_map_topic_, 10);
  vis_gt_clouds = nh_->create_publisher<sensor_msgs::msg::PointCloud2 >(par_.optimized_map_topic_+"_gt", 10);
  pub_gt_path = nh_->create_publisher<nav_msgs::msg::Path>(par_.gt_path_topic_, 10);
  pub_odom_path = nh_->create_publisher<nav_msgs::msg::Path>("odom_path", 10);
  pub_slam_path = nh_->create_publisher<nav_msgs::msg::Path>("slam_path", 10);
  graph_ = graph;
  if(par_.threading)
    th = new std::thread(&PoseGraphVis::VisualizeThread, this);
}

visualization_msgs::msg::Marker PoseGraphVis::CreateDefaultMarker(const std::string& ns){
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
  m.lifetime = rclcpp::Duration::from_seconds(0);
  m.pose.position.x = 0;
  m.pose.position.y = 0;
  m.pose.position.z = 0;
  m.pose.orientation.x = 0;
  m.pose.orientation.x = 0;
  m.pose.orientation.w = 1;
  m.pose.orientation.z = 0;
  return m;
}

visualization_msgs::msg::MarkerArray PoseGraphVis::ConstraintsToMarker(ConstraintType ct, ConstraintsHandler& ch,  RadarScanHandler& sh, const std_msgs::msg::ColorRGBA& color, bool absolute, bool ground_truth, const double& z_offset){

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
void PoseGraphVis::PublishConstraints( ConstraintsHandler& ch,  RadarScanHandler& sh){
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

void PoseGraphVis::ProcessFrame(){

  if(!this->par_.visualization_enabled_)
    return;

  graph_->m_graph.lock();

  std::vector<unsigned int> pose_id;
  rclcpp::Time t =  rclcpp::Clock{RCL_ROS_TIME}.now();

  pcl::PointCloud<pcl::PointXYZI>::Ptr merged(new pcl::PointCloud<pcl::PointXYZI>());
  pcl::PointCloud<pcl::PointXYZI>::Ptr merged_gt(new pcl::PointCloud<pcl::PointXYZI>());
  geometry_msgs::msg::TransformStamped trans_msg;


  int count = 0;
  for(auto && itr = graph_->GetPoses().begin(); itr != graph_->GetPoses().end() ; itr++)
    if (itr->second.has_Tgt_)
      count ++;
  RCLCPP_DEBUG(rclcpp::get_logger("PoseGraphVis"), "void PoseGraphVis::ProcessFrame()");

  Eigen::MatrixXd mest(count,3), mgt(count,3);
  size_t idx = 0;
  for(auto itr = graph_->GetPoses().begin(); itr != graph_->GetPoses().end(); itr++){
    if (itr->second.has_Tgt_) {
      mest.block<1,3>(idx,0) = itr->second.T.p.transpose();
      mgt.block<1,3>(idx++,0) = itr->second.Tgt.p.transpose();
    }
  }

  Eigen::Affine3d Tgtalign = Eigen::Affine3d::Identity();

  nav_msgs::msg::Path gt_path;
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = gt_path.header.frame_id = par_.world_frame;
  pose.header.stamp = gt_path.header.stamp = t;
  for(auto itr = graph_->GetPoses().begin(); itr != graph_->GetPoses().end(); itr++){
    if(std::distance(graph_->GetPoses().begin(), itr) % par_.skip_frames != 0)
      continue;

    pcl::PointCloud<pcl::PointXYZI> tmp; // Create map
    pcl::transformPointCloud(*itr->second.cloud_peaks_, tmp, itr->second.GetPose());
    *merged += tmp;

    if(itr->second.has_Tgt_){ // Create ground truth map
      pcl::PointCloud<pcl::PointXYZI> tmp_gt;
      pcl::transformPointCloud(*itr->second.cloud_peaks_, tmp_gt, Tgtalign*PoseCeresToEig(itr->second.Tgt));
      *merged_gt += tmp_gt;
    }


    //tf::Transform Tf;
    //tf::transformEigenToTF(itr->second.GetPose(), Tf);

    if(itr->second.has_Tgt_){
      auto Tgt = Tgtalign*PoseCeresToEig(itr->second.Tgt);
      //tf::transformEigenToTF(Tgt, Tf);

      pose.pose = tf2::toMsg(Tgt);
      gt_path.poses.push_back(pose);
    }
  }
  if(graph_->size()>0){
    Eigen::Affine3d T = std::prev(graph_->GetPoses().end())->second.GetPose();
    trans_msg = tf2::eigenToTransform(T);
    trans_msg.header.stamp = rclcpp::Clock{RCL_ROS_TIME}.now();
    trans_msg.header.frame_id = par_.world_frame;
    trans_msg.child_frame_id = "latest";
  }

  force_update_ = false;
  graph_->optimized = false;

  ConstraintsHandler constraints(graph_->GetConstraints());
  RadarScanHandler sh(graph_->GetPoses());
  PublishConstraints(constraints, sh);
  graph_->m_graph.unlock();

  Tb.sendTransform(trans_msg);
  merged_gt->header.frame_id = merged->header.frame_id = par_.world_frame;
  pcl_conversions::toPCL(rclcpp::Clock{RCL_ROS_TIME}.now(), merged->header.stamp);
  pcl_conversions::toPCL(rclcpp::Clock{RCL_ROS_TIME}.now(), merged_gt->header.stamp);
  sensor_msgs::msg::PointCloud2 merged_msg, merged_gt_msg;
  pcl::toROSMsg(*merged, merged_msg);
  pcl::toROSMsg(*merged_gt, merged_gt_msg);
  vis_clouds->publish(merged_msg);
  vis_gt_clouds->publish(merged_gt_msg);
  pub_gt_path->publish(gt_path);

  // Odometry/Slam trajectory path 
  nav_msgs::msg::Path odom_path, slam_path;
  geometry_msgs::msg::PoseStamped pose_odom, pose_slam;
  pose_odom.header.frame_id = odom_path.header.frame_id = par_.world_frame;
  pose_slam.header.frame_id = slam_path.header.frame_id = par_.world_frame;
  pose_odom.header.stamp = odom_path.header.stamp = t;
  pose_slam.header.stamp = slam_path.header.stamp = t;
  Eigen::Affine3d Todom = Eigen::Affine3d::Identity();
  Eigen::Affine3d Tslam = Eigen::Affine3d::Identity();
  for(auto itr = graph_->GetPoses().begin(); itr != graph_->GetPoses().end(); itr++){
    if(itr != graph_->GetPoses().begin()){
      Todom = Todom*constraints.RelativeMotion(std::prev(itr)->second.idx_, itr->second.idx_).inverse();
      Tslam = itr->second.GetPose();
      pose_odom.pose = tf2::toMsg(Todom);
      odom_path.poses.push_back(pose_odom);
      pose_slam.pose = tf2::toMsg(Tslam);
      slam_path.poses.push_back(pose_slam);
    }
  }
  pub_odom_path->publish(odom_path);
  pub_slam_path->publish(slam_path);
}

void PoseGraphVis::VisualizeThread(){

  rclcpp::Time tprev = rclcpp::Clock{RCL_ROS_TIME}.now();
  rclcpp::Rate r(100);
  while (rclcpp::ok() && !despawn_thread_) {

    if(par_.visualization_enabled_ && (rclcpp::Clock{RCL_ROS_TIME}.now()-tprev > rclcpp::Duration::from_seconds(par_.Tupd) || force_update_ || graph_->optimized) ){
      ProcessFrame();
      tprev = rclcpp::Clock{RCL_ROS_TIME}.now();
    }
    r.sleep();
  }
}

void PoseGraphVis::pubTFForPose(const std::vector<Eigen::Affine3d>& pose, const std::vector<std::string>& name, const rclcpp::Time& t)
{

  if (pose.size() != name.size())
    return;
  static tf2_ros::TransformBroadcaster Tbr(*rclcpp::Node::make_shared("posegraph_vis_tf2_broadcaster"));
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

void PublishMarkerArray(const std::string& topic, visualization_msgs::msg::MarkerArray& msg){
  typedef std::map<std::string,rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr> Publishers;
  static Publishers pubs;
  Publishers::iterator it = pubs.find(topic);
  if (it == pubs.end()){
    rclcpp::Node::SharedPtr nh = rclcpp::Node::make_shared("posegraph_vis_marker_pub");
    pubs[topic] =  nh->create_publisher<visualization_msgs::msg::MarkerArray>(topic,100);
    it = pubs.find(topic);
  }
  it->second->publish(msg);
}
}

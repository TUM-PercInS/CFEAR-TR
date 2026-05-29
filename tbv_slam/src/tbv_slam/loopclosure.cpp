#include "tbv_slam/loopclosure.h"

#include <boost/numeric/conversion/converter.hpp>
namespace tbv_slam{

void loopclosure::LoopClosureThread(){

  rclcpp::Rate r(50);

  while (rclcpp::ok()) {
    r.sleep();
    ProcessFrame();
  }
}
bool loopclosure::ProcessFrame(){
  return SearchAndAddConstraint();
}

bool loopclosure::FinishedLoopClosures() {
  odom_finished = true;
  return itr_current == graph_->GetPoses().end();
}

bool loopclosure::Register(const unsigned int from, const unsigned int to, const Eigen::Affine3d& Tfrom, const Eigen::Affine3d& Tto, Eigen::Affine3d& Talign, Eigen::Matrix<double, 6, 6> &reg_cov){
  // Build registration vectors
  auto normals_from = (*graph_)[from].cloud_normal_;
  auto normals_to = (*graph_)[to].cloud_normal_;
  std::vector<CFEAR_Radarodometry::MapNormalPtr> scans_vek{ normals_to, normals_from};
  std::vector<Eigen::Affine3d> T_vek{Tto, Tfrom};
  std::vector<Matrix6d> cov_vek{CFEAR_Radarodometry::Matrix6d::Identity(), CFEAR_Radarodometry::Matrix6d::Identity()};
  Covariance cov_sampled;

  // Ground truth - debug only
  const Eigen::Affine3d Tgt_from = PoseCeresToEig((*graph_)[from].Tgt);
  const Eigen::Affine3d Tgt_to = PoseCeresToEig((*graph_)[to].Tgt);
  const Eigen::Affine3d Tgt_diff = Tgt_to.inverse()*Tgt_from; // to -> from, for visualization of ground truth

  n_scan_normal_reg radar_reg(nh_, Str2Cost("P2D"), Str2loss("Cauchy"));
  radar_reg.SetParameters(4,10);

  const bool reg_success = radar_reg.Register(scans_vek, T_vek, cov_vek, false); // Register loop and current
  const Eigen::Affine3d Trevised = T_vek.back();

  // Visualize
  auto cloud_from = (*graph_)[from].cloud_nopeaks_;
  auto cloud_to = (*graph_)[to].cloud_nopeaks_;
  if(par_.visualize){
    MapPointNormal::PublishMap("map_point_normal_target", normals_to, Tto, "world", 45);// TARGET, loop (blue 45)
    CorAlignment::AlignmentQualityPlot::PublishCloud("registration/target", cloud_to, Tto, "target");

    MapPointNormal::PublishMap("map_point_normal_source", normals_from, Tfrom, "world", 192);// SOURCE, current (red 192)
    CorAlignment::AlignmentQualityPlot::PublishCloud("registration/source", cloud_from, Tfrom, "source");

    MapPointNormal::PublishMap("map_point_normal_source_revised", scans_vek.back(), Trevised, "world", 48);// SOURCE REVISED (green 48)
    CorAlignment::AlignmentQualityPlot::PublishCloud("registration/source_revised", cloud_from, Trevised, "source_revised");

    PoseGraphVis::pubTFForPose({Tto, Tfrom, Trevised, Tto*Tgt_diff}, {"target", "source", "source_revised", "source_gt"}, rclcpp::Clock{RCL_ROS_TIME}.now());
  }


  if(reg_success){ // remove this during evaluation
    Talign = Trevised.inverse()*Tto;
    reg_cov = cov_vek.back();
    reg_cov.block<3,3>(0,0) = Trevised.inverse().rotation()*reg_cov.block<3,3>(0,0)*Trevised.inverse().rotation().transpose(); //Change frame to Tprev
  }

  return reg_success;
}

Eigen::MatrixXd loopclosure::QualityToFeatures(std::map<std::string,double>& quality){
  const int features_size = par_.model_features.size();
  Eigen::MatrixXd X(1,features_size);
  int idx = 0;
  for(std::string feature : par_.model_features){
    X(0,idx++) = quality[feature];
  }
  return X;
}

double loopclosure::VerificationModel(std::map<std::string,double>& quality){
  Eigen::MatrixXd X = QualityToFeatures(quality);

  // If classifier is not fitted, use preset coef. FEATURES FOR (odom-bounds sc-sim alignment_quality)
  if(!verification_classifier_.IsFit()){
    Eigen::Matrix<double,1,3> coef;
    Eigen::Matrix<double,1,3> X_(X);
    coef << -2.89398535, -9.40230684, 0.23891265;
    const double bias = 2.67958289;
    const double z = coef*X_.transpose() + bias;
    const double p = 1.0/(1.0 + std::exp(-z));
    return p;
  }

  const double z =  verification_classifier_.predict_linear(X)(0);
  const double p = 1.0/(1.0 + std::exp(-z));
  return p;

}

void loopclosure::AddVerificationTrainingData(Constraint3d& constraint){
  if(par_.model_training_file_save != ""){
    std::pair<bool, bool> candiadte_status = graph_->eval_manager.getCandidateLoopStatus();   // Get status of candidate (check if ok to be used as training data)
    if(candiadte_status.second){
      Eigen::MatrixXd X = QualityToFeatures(constraint.quality);
      Eigen::VectorXd y(1);
      y << candiadte_status.first;
      std::cout << "Added training datapoint: y: " << y << ", X: " << X << std::endl;
      verification_classifier_.AddDataPoint(X, y);
    }
  }
}

void loopclosure::SaveVerificationTrainingData(){
  if(par_.model_training_file_save != ""){
    verification_classifier_.fit();
    const std::string training_data_path = ament_index_cpp::get_package_share_directory("tbv_slam") + "/model_parameters/" + par_.model_training_file_save;
    verification_classifier_.SaveData(training_data_path);
  }
}

void loopclosure::ApplyConstraints(std::vector<std::pair<double,Constraint3d>>& candidate_probabilities){
  if(candidate_probabilities.empty())
    return;

  // Sort probabilities (large to small)
  std::sort(candidate_probabilities.begin(), candidate_probabilities.end(), [](const std::pair<double,Constraint3d>& c1, const std::pair<double,Constraint3d>& c2){
    return c1.first > c2.first;
  });

  // Selection strategy for candidate ( BEST (first in sorted vector) or ALL )
  auto itr_end = par_.all_candidates ? candidate_probabilities.end() : ++candidate_probabilities.begin();
  for(auto itr = candidate_probabilities.begin(); itr != itr_end; ++itr){
    if(itr->first > par_.model_threshold){
      graph_->AddConstraintThSafe(itr->second);
      graph_->AddConstraintThSafe(CreateCandidateConstraint(itr->second.id_begin, itr->second.id_end, "Verified candidate" )); // Visualization Only
      std::cout << "FOUND LOOP between: " << itr->second.id_begin << " and " << itr->second.id_end << std::endl;

      if(par_.visualize){
        // Point clouds (src and target)
        Eigen::Affine3d T_src = (*graph_)[itr->second.id_begin].GetPose();
        Eigen::Affine3d T_target = (*graph_)[itr->second.id_end].GetPose();
        Eigen::Affine3d T_target_reg = T_src * PoseCeresToEig(itr->second.t_be);

        auto cloud_src = (*graph_)[itr->second.id_begin].cloud_nopeaks_;
        auto cloud_target = (*graph_)[itr->second.id_end].cloud_nopeaks_;
        CorAlignment::AlignmentQualityPlot::PublishCloud("demo/cloud_src_demo", cloud_src, T_src , "demo_src");
        CorAlignment::AlignmentQualityPlot::PublishCloud("demo/cloud_target_demo", cloud_target, T_target_reg , "demo_target");

        // Loop constraint (line between source and target)
        static rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub = nh_->create_publisher<visualization_msgs::msg::Marker>("demo/loop_marker", 100);

        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = "world";
        marker.ns = "demo_maker";
        marker.type = visualization_msgs::msg::Marker::LINE_LIST;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.pose.orientation.w = 1;
        marker.scale.x = 0.3;
        marker.color.a = 1.0;
        marker.color.r = 0.0;
        marker.color.g = 1.0;
        marker.color.b = 0.0;
        marker.header.stamp = rclcpp::Clock{RCL_ROS_TIME}.now();
        marker.id = itr->second.id_begin;
        
        geometry_msgs::msg::Point point_src, point_target;
        point_src = tf2::toMsg(Eigen::Vector3d(T_src.translation()));
        point_target = tf2::toMsg(Eigen::Vector3d(T_target.translation()));
        
        marker.points.push_back(point_src);
        marker.points.push_back(point_target);
        
        pub->publish(marker);  // Publish marker
      }

    }
  }
}

bool loopclosure::RegisterLoopCandidate(const unsigned int from, const unsigned int to, Constraint3d& constraint){
  if(par_.visualize){
    CorAlignment::AlignmentQualityPlot::PublishCloud("registration/verify_from", (*graph_)[from].cloud_nopeaks_, (*graph_)[from].GetPose() , "from");
    CorAlignment::AlignmentQualityPlot::PublishCloud("registration/verify_to", (*graph_)[to].cloud_nopeaks_, (*graph_)[to].GetPose() , "to");
  }

  Eigen::Affine3d T;

  const Eigen::Affine3d Tfrom =   (*graph_)[from].GetPose(); // use guess
  const Eigen::Affine3d Tto = Tfrom*PoseCeresToEig(constraint.t_be);
  if(par_.visualize){
    CorAlignment::AlignmentQualityPlot::PublishCloud("registration/target_actual",  (*graph_)[to].cloud_nopeaks_, (*graph_)[to].GetPose(), "target_actual");
  }

  Eigen::Affine3d Tdiff = Eigen::Affine3d::Identity();
  Matrix6d Cov = Matrix6d::Identity();
  bool reg_ok = true;
  if(par_.registration_disabled){
    Tdiff = (*graph_)[from].GetPose().inverse()*(*graph_)[to].GetPose(); // not tested
  }else{
    reg_ok = Register(from, to, Tfrom, Tto, Tdiff, Cov);
  }

  constraint.t_be = PoseEigToCeres(Tdiff);
  constraint.information = Cov.inverse();
  return reg_ok;
}
double loopclosure::VerifyLoopCandidate(Constraint3d& constraint){

  const Eigen::Affine3d Tfrom = (*graph_)[constraint.id_begin].GetPose();
  const Eigen::Affine3d Tto = Tfrom*PoseCeresToEig(constraint.t_be);
  const unsigned int from = constraint.id_begin;
  const unsigned int to  = constraint.id_end;

  auto t0 = std::chrono::system_clock::now();
  VerifyByAlignment(from, Tfrom, to, Tto, constraint.quality);
  auto t1 = std::chrono::system_clock::now();
  VerifyByOdometry(from, to, constraint.quality[ODOM_BOUNDS]);
  auto t2 = std::chrono::system_clock::now();
  const double verified_prob = par_.verification_disabled ? 0.0 : VerificationModel(constraint.quality);
  auto t3 = std::chrono::system_clock::now();
  CFEAR_Radarodometry::timing.Document("VerifyByAlignment", CFEAR_Radarodometry::ToMs(t1-t0));
  CFEAR_Radarodometry::timing.Document("VerifyByOdometry", CFEAR_Radarodometry::ToMs(t2-t1));
  CFEAR_Radarodometry::timing.Document("VerificationModel", CFEAR_Radarodometry::ToMs(t3-t2));
  return verified_prob;

}

double loopclosure::Distance(RadarScans::iterator& from, RadarScans::iterator& to){
  Pose3d p1 = (*from).second.T, p2 = (*to).second.T;
  double distance = (p2.p - p1.p).norm();
  return distance;
}

pcl::PointCloud<pcl::PointXYZI>::Ptr ScanContextClosure::ScansToLocalMap(RadarScans::iterator& itr){

  pcl::PointCloud<pcl::PointXYZI>::Ptr merged(new pcl::PointCloud<pcl::PointXYZI>());
  pcl::PointCloud<pcl::PointXYZI>::Ptr tmp(new pcl::PointCloud<pcl::PointXYZI>());
  const int nearby_elements = par_.DSCCP.N_aggregate ;
  for (int i = itr->second.idx_ - nearby_elements ; i <= itr->second.idx_ + nearby_elements && rclcpp::ok() ; i++)  {
    if(graph_->NodeExists(i)){
      if(par_.DSCCP.use_peaks)
        pcl::transformPointCloud( *(*graph_)[i].cloud_peaks_, *tmp, (*graph_)[i].GetPose() );
      else
        pcl::transformPointCloud( *(*graph_)[i].cloud_nopeaks_, *tmp, (*graph_)[i].GetPose() );
      *merged += *tmp;
    }
  }
  pcl::transformPointCloud(*merged, *merged, itr->second.GetPose().inverse());
  return merged;
}

void ScanContextClosure::CreateContext(RadarScans::iterator& itr, Eigen::Affine3d& Todom){
  auto t = std::chrono::system_clock::now();
  auto merged = ScansToLocalMap(itr);

  if(par_.visualize){
    CorAlignment::AlignmentQualityPlot::PublishCloud("loopclosure/context", merged, itr->second.GetPose(), "context");
  }
  rsc_.makeAndSaveScancontextAndKeysRadarCloud(merged, itr->second.GetPose());
  auto tend = std::chrono::system_clock::now();
}

bool ScanContextClosure::SearchAndAddConstraint(){

  static rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub = nh_->create_publisher<nav_msgs::msg::Odometry>("odometry_vis", 100);

  std::vector< std::pair<unsigned int, unsigned int> >  candidates_itrs;
  graph_->m_graph.lock();
  ConstraintsHandler ch(graph_->GetConstraints());
  if (!scan_iterator_initialized_) {
    if (graph_->GetPoses().size() > 0) {
      itr_current = std::next(graph_->GetPoses().begin(), 0);
      scan_iterator_initialized_ = true;
    } else {
      graph_->m_graph.unlock();
      return false;
    }
  }
  auto itr_begin = graph_->GetPoses().begin();
  auto itr_end = std::prev(graph_->GetPoses().end());
  if (!par_.threading || odom_finished) {
    itr_end = graph_->GetPoses().end(); // if no threading is used, prevent not using the last node
  }

  size_t count_itrs = 0;
  auto t1 = std::chrono::system_clock::now();
  graph_->m_graph.unlock();

  for( ; itr_current != itr_end && rclcpp::ok() ; itr_current++){
    if(++count_itrs == 200){ // max 5 iterations at a time
      std::cout << "Pause SC loop" << std::endl;
      break;
    }
    auto t0 = std::chrono::system_clock::now();
    Eigen::Affine3d current_pose = itr_current->second.GetPose();
    nav_msgs::msg::Odometry pose_msg;
    pose_msg.header.stamp = rclcpp::Clock{RCL_ROS_TIME}.now();
    pose_msg.header.frame_id = "world";
    pose_msg.pose.pose = tf2::toMsg(current_pose);
    pub->publish(pose_msg);

    if(itr_current != itr_begin ){
      Todom_ = Todom_*ch.RelativeMotion(std::prev(itr_current)->second.idx_, itr_current->second.idx_);
    }
    if (origin_attempted_.find(itr_current->second.idx_) != origin_attempted_.end() || itr_begin == itr_end){
      continue;
    }

    auto t1 = std::chrono::system_clock::now();
    CreateContext(itr_current, Todom_);
    auto t2 = std::chrono::system_clock::now();
    CFEAR_Radarodometry::timing.Document("Descriptor", CFEAR_Radarodometry::ToMs(t2-t1));

    const auto candidates = rsc_.detectLoopClosureID();
    auto t3 = std::chrono::system_clock::now();
    CFEAR_Radarodometry::timing.Document("Detect loop", CFEAR_Radarodometry::ToMs(t3-t2));

    if(candidates.empty()){
      graph_->UpdateStatistics(std::make_pair(itr_current->second.idx_,itr_current->second.idx_), Eigen::Affine3d::Identity(), {{ODOM_BOUNDS,1.0},{SC_SIM,2.0},{COMBINED_COST,-20.0}}, -1); // Force classified as not a loop
    }
    std::vector<std::pair<double, Constraint3d>> candidate_probabilities;

    for(auto itr = candidates.begin() ;  itr != candidates.end() ; itr++  ){
      auto t5 = std::chrono::system_clock::now();
      unsigned int idx_from = itr_current->second.idx_;
      unsigned int idx_to = itr->nn_idx;

      // Visualize candidate "descriptor"
      Eigen::Affine3d T = (*graph_)[idx_to].GetPose();
      auto radar_itr = graph_->GetPoses().Get(idx_to);
      auto merged = ScansToLocalMap(radar_itr);
      if(par_.visualize){
        CorAlignment::AlignmentQualityPlot::PublishCloud("loopclosure/context_to", merged, T , "to");
      }

      unsigned int guess_nr = std::distance(candidates.begin(),itr);
      const float sc_cand_yaw = itr->yaw_diff_rad;
      const float sc_cand_sim = itr->min_dist;
      auto trusted_candidate = std::make_pair(idx_from,idx_to);

      if(par_.speedup && itr->min_dist_odom > 0.7 ){
        graph_->UpdateStatistics(std::make_pair(idx_from,idx_to), Eigen::Affine3d::Identity(), {{ODOM_BOUNDS,itr->min_dist_odom},{SC_SIM,itr->min_dist},{COMBINED_COST,-20}}, guess_nr); // Force classified as not a loop
        auto t7 = std::chrono::system_clock::now();
        CFEAR_Radarodometry::timing.Document("Loop-full", CFEAR_Radarodometry::ToMs(t7-t0));
        continue;
      }


      // Create a "guess"
      const double src_yaw_offset = -sc_cand_yaw;

      const auto rot_offset = Eigen::AngleAxisd(-src_yaw_offset, Eigen::Vector3d::UnitZ());
      const Eigen::Affine3d transl_offset = itr->Taug.inverse();
      const Eigen::Affine3d Tsrcguess =  transl_offset*rot_offset;

      if(par_.visualize){
        graph_->AddConstraintThSafe(CreateCandidateConstraint(idx_from, idx_to, "Trusted candidate")); // Visualization Only
      }
      Constraint3d ApperanceCandidate = CreateAppearanceConstraint(idx_from, idx_to, sc_cand_sim, Tsrcguess);

      auto t6 = std::chrono::system_clock::now();
      bool reg_ok = RegisterLoopCandidate(idx_from, idx_to, ApperanceCandidate);
      auto t7 = std::chrono::system_clock::now();
      CFEAR_Radarodometry::timing.Document("Register", CFEAR_Radarodometry::ToMs(t7-t6));

      const double prob = VerifyLoopCandidate(ApperanceCandidate);
      auto t8 = std::chrono::system_clock::now();
      CFEAR_Radarodometry::timing.Document("Verify loop candidate", CFEAR_Radarodometry::ToMs(t8-t7));

      candidate_probabilities.push_back(std::make_pair(prob, ApperanceCandidate));
      
      graph_->UpdateStatistics(trusted_candidate, PoseCeresToEig(ApperanceCandidate.t_be), ApperanceCandidate.quality, guess_nr); // add statistics to evaluate if at least one of the candidates is a real loop
      auto t9 = std::chrono::system_clock::now();
      CFEAR_Radarodometry::timing.Document("gather statistics", CFEAR_Radarodometry::ToMs(t9-t8));

      if (par_.model_training_file_save != "") {
        AddVerificationTrainingData(ApperanceCandidate);  // Add training data to verification_model_
      }
    }

    auto t10 = std::chrono::system_clock::now();
    ApplyConstraints(candidate_probabilities);  // Apply contraints depending on candidate probabilities and selected strategy
    auto t11 = std::chrono::system_clock::now();
    CFEAR_Radarodometry::timing.Document("Apply contraints", CFEAR_Radarodometry::ToMs(t11-t10));

    //graph_->m_graph.unlock();
    auto t_end = std::chrono::system_clock::now();
    CFEAR_Radarodometry::timing.Document("Loop-full", CFEAR_Radarodometry::ToMs(t_end-t0));
    //cout << "loop: " << tend - t << std::endl;
  }

  if(itr_current == itr_end){
    if (par_.model_training_file_save != "") {
      SaveVerificationTrainingData(); // Save training data from verification_model_
    }
    return false;
  }else{
    return true;
  }
}

void loopclosure::VerifyByAlignment(const unsigned int from, const Eigen::Affine3d& Tfrom_revised, const unsigned int to, const Eigen::Affine3d& Tfixed, std::map<std::string,double>& quality){
  ScanLearningInterface::s_scan sfrom = {Tfrom_revised, (*graph_)[from].cloud_nopeaks_, (*graph_)[from].cloud_peaks_, (*graph_)[from].cloud_normal_};
  ScanLearningInterface::s_scan sto   = {Tfixed,        (*graph_)[to].cloud_nopeaks_,   (*graph_)[to].cloud_peaks_,   (*graph_)[to].cloud_normal_};
  Eigen::MatrixXd xcoral, xcfear;
  bool valid = true;
  sli_.PredAlignment(sfrom, sto, quality, xcoral, xcfear, valid);
}
void loopclosure::VerifyByOdometry(const unsigned int from, const unsigned int to, double& similarity){
  if(!par_.verify_via_odometry)
  {
    similarity = 1;
    return;
  }

  ConstraintsHandler ch(graph_->GetConstraints());
  Eigen::Affine3d Todom = Eigen::Affine3d::Identity();
  double odom_trav_distance = 0;
  for (unsigned int i = to ; i < from; i++) {
    Eigen::Affine3d Tdiff = ch.RelativeMotion(i,i+1);
    odom_trav_distance += Tdiff.translation().norm();
    Todom = Todom*Tdiff;
  }
  const double odom_est_distance = Todom.translation().norm();
  const double error = std::max(odom_est_distance - 5.0 ,0.0); // if within 5 meters, always considered nearby
  const double rel_error = error/odom_trav_distance;
  const double probabi1lity = exp(-rel_error*rel_error/(2*par_.odom_sigma_error*par_.odom_sigma_error));
  similarity = 1 - probabi1lity;
  // (1) Future work use a more sophisticated model with coupled rotation and translation.
  //Eliazar A. E. Eliazar and R. Parr, “Learning probabilistic motion models for
  //mobile robots,” in Proc. of the International Conference on Machine
  //Learning (ICML). ACM Press, 2004, p. 32

  // (2) Future work include scan context yaw guess. If the guess is inconsistent with odometry thats an additional clue something is messed up
}

}

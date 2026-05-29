#include "cfear_radarodometry/n_scan_normal.h"
namespace CFEAR_Radarodometry {

n_scan_normal_reg::n_scan_normal_reg(rclcpp::Node::SharedPtr nh) : Registration(nh){
  this->problem_ = nullptr;
  this->options_.max_num_iterations = 20;
  //this->options_.linear_solver_type = ceres::DENSE_SCHUR;

  //These guys are used by default
  //this->options_.minimizer_type = ceres::TRUST_REGION;
  //this->options_.trust_region_strategy_type = ceres::TrustRegionStrategyType::LEVENBERG_MARQUARDT;

}
void n_scan_normal_reg::SetParameters(unsigned int max_itr_association, unsigned int max_itr_solver){
  this->max_itr_association_ = max_itr_association;
  this->options_.max_num_iterations = max_itr_solver;

}

void n_scan_normal_reg::SetLocalizationWindowSize(const int localization_window_size){
  this->localization_window_size = localization_window_size;
}

n_scan_normal_reg::n_scan_normal_reg(rclcpp::Node::SharedPtr nh, const cost_metric &cost,loss_type loss, double loss_limit, const weightoption opt, const double& res) : n_scan_normal_reg(nh)
{
  cost_ = cost;
  loss_ = loss;
  loss_limit_ = loss_limit;
  weight_opt_ = opt;
  radius_ = res;
}

bool n_scan_normal_reg::Register(std::vector<MapNormalPtr>& scans, std::vector<Eigen::Affine3d>& Tsrc, std::vector<Matrix6d> &reg_cov, bool soft_constraints){
  const size_t n_scans = scans.size();
  assert(Tsrc.size()==n_scans && reg_cov.size()==n_scans);
  InitFixedBlocks(n_scans, localization_window_size);


  parameters.resize(n_scans,std::vector<double>());
  for(size_t i = 0 ; i<n_scans ; i++){
    Affine3dToVectorXYeZ(Tsrc[i], parameters[i]);
    assert(scans[i]!=nullptr);
  }

  Eigen::Vector3d guess;
  Affine3dToEigVectorXYeZ(Tsrc.back(), guess);

  bool success = true;


  std::vector<double> prev_par = parameters.back();
  double prev_score = std::numeric_limits<double>::max();
  for(itr_ = 1 ; itr_<= max_itr_association_ && success; itr_++){
    scan_associations_.clear();
    weight_associations_.clear();
    success = BuildOptimizationProblem(scans, reg_cov.back(), guess, soft_constraints);

    if(!success)
      break;

    success = SolveOptimizationProblem();
    //  FOr visualization only
    if(success)
      for(size_t i = 0 ; i<n_scans ; i++)
          Tsrc[i] = vectorToAffine3d(parameters[i]);

    double current_score = summary_.final_cost;
    const double rel_improvement = (prev_score-current_score)/prev_score;
    const Eigen::Vector2d trans_diff(parameters.back()[0] - prev_par[0],parameters.back()[1] - prev_par[1]);

    if( itr_ > min_itr_){
      if(prev_score < current_score) // potential problem, recover to prev iteration
      {
        parameters.back() = prev_par;
        break;
      }
      else if(rel_improvement < score_tolerance ){
        break;
      }
      else if(summary_.iterations.back().relative_decrease < score_tolerance  || summary_.iterations.size()==1){ // this is a sign
        break;
      }
    }
    prev_score = current_score;
    prev_par = parameters.back();
  }
  CFEAR_Radarodometry::timing.Document("itrs", (double)itr_);

  if(success){
    score_ = this->summary_.final_cost/this->summary_.num_residuals;
    Eigen::Matrix<double,6,1> m;

    m<< 0.1*0.1, 0.1*0.1, 0, 0, 0, 0.01*0.01;
    for(size_t i=0;i<n_scans;i++)
      reg_cov[i] = m.asDiagonal();

    for(size_t i = 0 ; i<n_scans ; i++)
      Tsrc[i] = vectorToAffine3d(parameters[i]);

    success = GetCovariance(reg_cov.back());

    return success;
  }
  else return false;

}
bool n_scan_normal_reg::GetCost(std::vector<MapNormalPtr>& scans, std::vector<Eigen::Affine3d>& Tsrc, double& score, std::vector<double>& residuals){
  size_t n_scans = scans.size();
  assert( Tsrc.size()==n_scans && n_scans >= 2);
  fixedBlock_ = std::vector<bool>(n_scans,true);
  fixedBlock_.back() = false;

  parameters.resize(n_scans,std::vector<double>());
  for(size_t i = 0 ; i<n_scans ; i++){
    Affine3dToVectorXYeZ(Tsrc[i], parameters[i]);
    assert(scans[i]!=nullptr);
  }
  scan_associations_.clear();
  weight_associations_.clear();

  if(!BuildOptimizationProblem(scans))
    return false;
  CHECK(problem_ != nullptr);
  if(problem_->NumResiduals()<=1){
    std::cout<<"too few residuals: "<<problem_->NumResiduals()<<std::endl;
    return false;
  }
  ceres::Problem::EvaluateOptions opt;
  bool success = problem_->Evaluate(opt, &score, &residuals, nullptr, nullptr);
  score_ = score/( std::max((int)residuals.size(),1) );
  return success;
}

void n_scan_normal_reg::AddScanPairCost(MapNormalPtr& target_local, MapNormalPtr& src_local, const Eigen::Affine2d& Ttar, const Eigen::Affine2d& Tsrc, const size_t scan_idx_tar, const size_t scan_idx_src){



  const double angle_outlier = std::cos(M_PI/6.0);
  const int_pair scan_pair = std::make_pair(scan_idx_tar, scan_idx_src);
  std::unordered_map<size_t,double> stamps;
  const double curr_radius = (itr_ == 1) ? 2*radius_ : radius_; // course to fine strategy

  Eigen::Affine2d Tsrctotar = Ttar.inverse()*Tsrc;    // Associate in global reference frame based normals and center
  for(size_t src_idx=0 ; src_idx<src_local->GetSize() ; src_idx++){

    const Eigen::Vector2d src_trans_mean  = Tsrctotar*src_local->GetMean2d(src_idx); //src_means_proj.block<2,1>(0,src_idx);
    rclcpp::Time t0 = rclcpp::Clock(RCL_SYSTEM_TIME).now();
    std::vector<int> tar_idx_nearby = target_local->GetClosestIdx(src_trans_mean, curr_radius);
    rclcpp::Time t1 = rclcpp::Clock(RCL_SYSTEM_TIME).now();
    int max_n_terms = 1, n_terms = 0;
    for(auto &&tar_idx : tar_idx_nearby){
      const Eigen::Vector2d src_normal_trans = Tsrctotar.linear()* src_local->GetNormal2d(src_idx);
      const Eigen::Vector2d tar_normal = target_local->GetNormal2d(tar_idx);  
      const double direction_similarity = std::max(src_normal_trans.dot(tar_normal), 0.0);
      if(direction_similarity > angle_outlier){ // Gives slightly better accuracy and runtime-performance
        rclcpp::Time t2 = rclcpp::Clock(RCL_SYSTEM_TIME).now();
        const double n_src = static_cast<double>(src_local->GetCell(src_idx).Nsamples_);
        const double n_tar = static_cast<double>(target_local->GetCell(tar_idx).Nsamples_);

        const double plan_src = src_local->GetCell(src_idx).GetPlanarity();
        const double plan_tar = target_local->GetCell(tar_idx).GetPlanarity();

        weight_associations_[scan_pair].push_back(Weights(n_src, n_tar, direction_similarity, plan_src, plan_tar));
        scan_associations_[scan_pair].push_back(std::make_pair(tar_idx,src_idx));

        rclcpp::Time t3 = rclcpp::Clock(RCL_SYSTEM_TIME).now();
        if(++n_terms==max_n_terms)
          break;

      }
    }
  }

  // For now this only interates over one correspondance
  for(size_t i=0 ; i<scan_associations_[scan_pair].size() ; i++){
    rclcpp::Time t4 = rclcpp::Clock(RCL_SYSTEM_TIME).now();
    const size_t ass_tar_idx = scan_associations_[scan_pair][i].first;
    const size_t ass_src_idx = scan_associations_[scan_pair][i].second;
    const Eigen::Vector2d tar_mean = target_local->GetMean2d(ass_tar_idx);
    const Eigen::Vector2d src_mean = src_local->GetMean2d(ass_src_idx);
    const double weight_after_loss = weight_associations_[scan_pair][i].GetWeight(weight_opt_);
    ceres::LossFunction* ceres_loss = new ceres::ScaledLoss(GetLoss(), weight_after_loss, ceres::TAKE_OWNERSHIP); // Important, loss should be applied after Mr. Huber
    ceres::CostFunction* cost_function = nullptr;
    if(cost_ == cost_metric::P2L){
      const Eigen::Vector2d tar_normal = target_local->GetNormal2d(ass_tar_idx);
      if(efficient_implementation)
        cost_function = P2LEfficientCost::Create(Ttar*tar_mean, Ttar.linear()*tar_normal, src_mean);
      else {
        cost_function = P2LCost::Create(tar_mean, tar_normal, src_mean);
      }
    }
    else if( cost_ == cost_metric::P2D){

      Eigen::Matrix2d reg_mat;
      reg_mat<<regularization_, 0, 0, regularization_;
      const Eigen::Matrix2d tar_cov = (reg_mat + Ttar.linear()*target_local->GetCov2d(ass_tar_idx)*Ttar.linear().transpose())*cov_scale_ ;
      const Eigen::Matrix2d sqrt_information = tar_cov.inverse().llt().matrixL();
      cost_function = P2DEfficientCost::Create(Ttar*tar_mean, sqrt_information , src_mean);
    }
    else{
      if(efficient_implementation)
        cost_function = P2PEfficientCost::Create(Ttar*tar_mean, src_mean);
      else
        cost_function = P2PCost::Create(tar_mean, src_mean);


    }

    if(efficient_implementation)
      problem_->AddResidualBlock(cost_function, ceres_loss, parameters[scan_idx_src].data());
    else
      problem_->AddResidualBlock(cost_function, ceres_loss, parameters[scan_idx_tar].data(), parameters[scan_idx_src].data());
    rclcpp::Time t5 = rclcpp::Clock(RCL_SYSTEM_TIME).now();
  }
}

bool n_scan_normal_reg:: BuildOptimizationProblem(std::vector<MapNormalPtr>& scans, const Eigen::MatrixXd& cov, const Eigen::Vector3d& guess, bool soft_constraints){


  std::vector<Eigen::Affine2d> Tvek(scans.size());
  problem_ = std::shared_ptr<ceres::Problem>(new ceres::Problem());
  for(size_t i=0 ; i<scans.size() ; i++){ // project scans [targets] into world frame using transformation parameters, src is always given in the local reference frame.
    problem_->AddParameterBlock(parameters[i].data(), 3);
    Eigen::Affine3d T = vectorToAffine3d(parameters[i]);
    Tvek[i] = Eigen::Translation2d(T.translation().topRows<2>()) * T.linear().topLeftCorner<2,2>();
  }

  CHECK(problem_ != nullptr);

  for(size_t i=0 ; i<scans.size() ; i++)
    for(size_t j=0 ; j<scans.size() ; j++)
      if( !(fixedBlock_[j] && fixedBlock_[i]) && i!=j){ // if not both fixed, and i!=j
        if( (mode_ == incremental_last_to_previous && j > i && !fixedBlock_[j])
            || mode_ == many_to_many_refinement){ // only refine last parameter
          if ((Tvek[i].inverse() * Tvek[j]).translation().norm() < 100.) // only consider close scans
            AddScanPairCost(scans[i], scans[j], Tvek[i], Tvek[j], i, j);
        }
      }
      
  if(problem_->NumResiduals()<=1)
    return false;

  if(soft_constraints){
    Eigen::Matrix3d guess_inf_sqrt = Cov6to3(cov).inverse().llt().matrixL();
    ceres::CostFunction* cost_function = mahalanobisDistanceError::Create(guess, guess_inf_sqrt, sqrt(scans.back()->GetSize()));
    problem_->AddResidualBlock(cost_function, nullptr, parameters.back().data());
  }

  if(fixedBlock_.size()==0)
    problem_->SetParameterBlockConstant(parameters[0].data());
  else if(fixedBlock_.size() == parameters.size()){
    for (size_t i=0 ; i<fixedBlock_.size() ; i++)
      if(fixedBlock_[i])
        problem_->SetParameterBlockConstant(parameters[i].data());
  }
  else {
    std::cerr<<"Fixed Block size error"<<std::endl;
    exit(0);
  }
  return true;
}
bool n_scan_normal_reg::GetCovariance(Matrix6d &Cov){

  // then normal solve your problem
  // After the solve is completed, please call the code

  ceres::Covariance::Options opt;
  ceres::Covariance covariance(opt);
  std::vector<std::pair<const double*, const double*> > covariance_blocks;
  double* v = parameters[parameters.size()-1].data();
  covariance_blocks.push_back(std::make_pair(v, v));
  bool cov_deficient = !covariance.Compute(covariance_blocks, problem_.get());
  if(cov_deficient)
    return false;
  else{
    double covariance_xx[3 * 3];
    covariance.GetCovarianceBlock(v, v, covariance_xx);
    //DONE BUT IT IS BAD: Should be scaled by num. of residuals and score (Andrea Censi 2007, (3))
    if(summary_.num_residuals_reduced-summary_.num_parameters_reduced==0) return false;
    //Eigen::MatrixXd cmat = 30*(summary_.final_cost/(summary_.num_residuals_reduced-summary_.num_parameters_reduced))
    //        * Eigen::Map<Eigen::Matrix<double,3,3>>(covariance_xx);
    /**/
    Eigen::MatrixXd cmat = (summary_.final_cost/(summary_.num_residuals_reduced-summary_.num_parameters_reduced)) * Eigen::Map<Eigen::Matrix<double,3,3>>(covariance_xx);

    Eigen::Matrix2d cov_xy = cmat.block<2,2>(0,0);
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es(cov_xy);
    Eigen::Vector2d eigenvalues = es.eigenvalues();
    Eigen::Matrix2d eigenvectors = es.eigenvectors();
    // Rescale eigenvalues if the ratio exceeds 10
    double max_eigenvalue = eigenvalues.maxCoeff();
    double min_eigenvalue = eigenvalues.minCoeff();
    if (min_eigenvalue > 0 && max_eigenvalue / min_eigenvalue > 4.) {
      double scale = max_eigenvalue / 4.;
      eigenvalues = eigenvalues.unaryExpr([&](double v) { return std::max(v, scale); });
      cov_xy = eigenvectors * eigenvalues.asDiagonal() * eigenvectors.transpose();
      cmat.block<2,2>(0,0) = cov_xy;
    }

    // The original way by Daniel:
    // Eigen::MatrixXd cmat =  2.0 * Eigen::Map<Eigen::Matrix<double,3,3> >(covariance_xx); // Magic constat based on data

    Cov = Eigen::Matrix<double,6,6>::Identity();
    Cov.block<2,2>(0,0) = cmat.block<2,2>(0,0);
    Cov(5,5) = cmat(2,2);
    Cov(0,5) = cmat(0,2);
    Cov(5,0) = cmat(2,0);
    return true;
  }
}

bool n_scan_normal_reg::SolveOptimizationProblem(){

  CHECK(problem_ != nullptr);
  if(problem_->NumResiduals()<=1){
    std::cout<<"too few residuals: "<<problem_->NumResiduals()<<std::endl;
    return false;
  }
  ceres::Solve(options_, problem_.get(), &summary_);
  return summary_.IsSolutionUsable();
}


}

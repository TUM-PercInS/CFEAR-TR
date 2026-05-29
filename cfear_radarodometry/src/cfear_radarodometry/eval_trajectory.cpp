#include "cfear_radarodometry/eval_trajectory.h"
#include <unsupported/Eigen/MatrixFunctions>

namespace CFEAR_Radarodometry {


EvalTrajectory::EvalTrajectory(const EvalTrajectory::Parameters& pars, const rclcpp::Node::SharedPtr& nh, const bool disable_callback) :par(pars), nh_(nh), br(*nh_) {

  if(!disable_callback){
    assert(!par.odom_gt_topic.empty() && !par.odom_est_topic.empty());
    if(par.synced_callback){
      pose_sub_gt  = std::make_shared<message_filters::Subscriber<nav_msgs::msg::Odometry>>(nh_, par.odom_gt_topic);
      pose_sub_est  = std::make_shared<message_filters::Subscriber<nav_msgs::msg::Odometry>>(nh_, par.odom_est_topic);
      std::cout << par.odom_gt_topic << std::endl;
      std::cout << par.odom_est_topic << std::endl;
      sync = std::make_shared<message_filters::Synchronizer<double_odom>>(double_odom(100), *pose_sub_gt, *pose_sub_est);
      sync->registerCallback(std::bind(&EvalTrajectory::CallbackSynchronized, this, std::placeholders::_1, std::placeholders::_2));
    }
    else{
      sub_est = nh_->create_subscription<nav_msgs::msg::Odometry>(par.odom_est_topic, 1000, std::bind(&EvalTrajectory::CallbackEst, this, std::placeholders::_1));
      sub_gt = nh_->create_subscription<nav_msgs::msg::Odometry>(par.odom_gt_topic, 1000, std::bind(&EvalTrajectory::CallbackGT, this, std::placeholders::_1));
    }
  }
}


void EvalTrajectory::CallbackSynchronized(const nav_msgs::msg::Odometry::ConstSharedPtr& msg_est, const nav_msgs::msg::Odometry::ConstSharedPtr& msg_gt){
  Eigen::Affine3d T;
  Covariance cov;

  cov = Eigen::Map<const Covariance>(msg_est->pose.covariance.data());       // the assignment makes a copy - safe
  tf2::fromMsg(msg_est->pose.pose, T);
  gt_vek.push_back(poseStamped(T, cov, msg_est->header.stamp));

  cov = Eigen::Map<const Covariance>(msg_gt->pose.covariance.data());
  tf2::fromMsg(msg_gt->pose.pose, T);
  est_vek.push_back(poseStamped(T, cov, msg_gt->header.stamp));
}
void EvalTrajectory::CallbackEigen(const poseStamped& Test, const poseStamped& Tgt){
  gt_vek.push_back(Tgt);
  est_vek.push_back(Test);
}
void EvalTrajectory::CallbackGTEigen(const poseStamped& Tgt){
  gt_vek.push_back(Tgt);
}

void EvalTrajectory::CallbackESTEigen(const poseStamped& Test){
  est_vek.push_back(Test);
}


void EvalTrajectory::CallbackGT(const nav_msgs::msg::Odometry::ConstSharedPtr &msg){
  Eigen::Affine3d T;
  Covariance cov;
  rclcpp::Time t = msg->header.stamp;
  tf2::fromMsg(msg->pose.pose, T);
  cov = Eigen::Map<const Covariance>(msg->pose.covariance.data());
  gt_vek.push_back(poseStamped(T, cov, t));
}


void EvalTrajectory::CallbackEst(const nav_msgs::msg::Odometry::ConstSharedPtr &msg){
  Eigen::Affine3d T;
  Covariance cov;
  tf2::fromMsg(msg->pose.pose, T);
  rclcpp::Time t = msg->header.stamp;
  cov = Eigen::Map<const Covariance>(msg->pose.covariance.data());
  est_vek.push_back(poseStamped(T, cov, t));
}

std::string EvalTrajectory::DatasetToSequence(const std::string& dataset){
  if(dataset=="2019-01-10-11-46-21-radar-oxford-10k")
    return "00.txt";
  else if(dataset=="2019-01-10-12-32-52-radar-oxford-10k")
    return "01.txt";
  else if(dataset=="2019-01-10-14-02-34-radar-oxford-10k")
    return "02.txt";
  else if(dataset=="2019-01-10-14-36-48-radar-oxford-10k-partial")
    return "03.txt";
  else if(dataset=="2019-01-10-14-50-05-radar-oxford-10k")
    return "04.txt";
  else if(dataset=="2019-01-10-15-19-41-radar-oxford-10k")
    return "05.txt";
  else if(dataset=="2019-01-11-12-26-55-radar-oxford-10k")
    return "06.txt";
  else if(dataset=="2019-01-11-13-24-51-radar-oxford-10k")
    return "07.txt";
  else if(dataset=="2019-01-11-14-02-26-radar-oxford-10k")
    return "08.txt";
  else if(dataset=="2019-01-11-14-37-14-radar-oxford-10k")
    return "09.txt";
  else if(dataset=="2019-01-14-12-05-52-radar-oxford-10k")
    return "10.txt";
  else if(dataset=="2019-01-14-12-41-28-radar-oxford-10k")
    return "11.txt";
  else if(dataset=="2019-01-14-13-38-21-radar-oxford-10k")
    return "12.txt";
  else if(dataset=="2019-01-14-14-15-12-radar-oxford-10k")
    return "13.txt";
  else if(dataset=="2019-01-14-14-48-55-radar-oxford-10k")
    return "14.txt";
  else if(dataset=="2019-01-15-12-01-32-radar-oxford-10k")
    return "15.txt";
  else if(dataset=="2019-01-15-12-52-32-radar-oxford-10k-partial")
    return "16.txt";
  else if(dataset=="2019-01-15-13-06-37-radar-oxford-10k")
    return "17.txt";
  else if(dataset=="2019-01-15-13-53-14-radar-oxford-10k")
    return "18.txt";
  else if(dataset=="2019-01-15-14-24-38-radar-oxford-10k")
    return "19.txt";
  else if(dataset=="2019-01-16-11-53-11-radar-oxford-10k")
    return "20.txt";
  else if(dataset=="2019-01-16-13-09-37-radar-oxford-10k")
    return "21.txt";
  else if(dataset=="2019-01-16-13-42-28-radar-oxford-10k")
    return "22.txt";
  else if(dataset=="2019-01-16-14-15-33-radar-oxford-10k")
    return "23.txt";
  else if(dataset=="2019-01-17-11-46-31-radar-oxford-10k")
    return "24.txt";
  else if(dataset=="2019-01-17-12-48-25-radar-oxford-10k")
    return "25.txt";
  else if(dataset=="2019-01-17-13-26-39-radar-oxford-10k")
    return "26.txt";
  else if(dataset=="2019-01-17-14-03-00-radar-oxford-10k")
    return "27.txt";
  else if(dataset=="2019-01-18-12-42-34-radar-oxford-10k")
    return "28.txt";
  else if(dataset=="2019-01-18-14-14-42-radar-oxford-10k")
    return "29.txt";
  else if(dataset=="2019-01-18-14-46-59-radar-oxford-10k")
    return "30.txt";
  else if(dataset=="2019-01-18-15-20-12-radar-oxford-10k")
    return "31.txt";
  else if(dataset=="2019-01-18-14-46-59-radar-oxford-10k")
    return "32.txt";
  else return "01.txt";

}

void EvalTrajectory::Write(const std::string& path, const poseStampedVector& v){
  std::ofstream evalfile;
  std::cout<<"Saving: "<<v.size()<<" poses to file: "<<path<<std::endl;
  evalfile.open(path);
  for(size_t i=0;i<v.size();i++){
    // get the Affine3d matrix from the tuple
    Eigen::MatrixXd m(v[i].pose.matrix());
    // print to the file
    evalfile << std::fixed << std::showpoint;
    assert(m.rows()== 4 && m.cols()==4);
    evalfile << MatToString(m) << std::endl;
  }
  evalfile.close();
  return;
}

void EvalTrajectory::WriteTUM(const std::string& path, const poseStampedVector& v){
    std::ofstream evalfile;
    std::cout<<"Saving: "<<v.size()<<" poses to file: "<<path<<std::endl;
    evalfile.open(path);

    for(size_t i=0;i<v.size();i++){
        // print the timestamp
        //evalfile << v[i].t.sec << "." << std::setfill('0') << std::setw(9) << v[i].t.nsec << " " << std::setw(0);
        evalfile << std::fixed << std::setprecision(9) << v[i].t.seconds() << std::defaultfloat << " " << std::setw(0);

        // get the Affine3d pose and quaternion
        // print the pose to the file
        evalfile << std::fixed << std::setprecision(4);
        evalfile << v[i].pose.translation().x() << " " << v[i].pose.translation().y() << " " << v[i].pose.translation().z() << " ";
        Eigen::Quaterniond quat(v[i].pose.rotation());  // print as a quaternion
        evalfile << std::defaultfloat;
        evalfile << quat.x() << " " << quat.y() << " " << quat.z() << " " << quat.w();

        evalfile << std::endl;
    }
    evalfile.close();
    return;
}


void EvalTrajectory::WriteCov(const std::string& path, const poseStampedVector& v){
    std::ofstream evalfile;
    std::cout<<"Saving: "<<v.size()<<" covariances to file: "<<path<<std::endl;
    evalfile.open(path);

    for(size_t i=0;i<v.size();i++){
        // print the timestamp
        //evalfile << v[i].t.sec << "." << std::setfill('0') << std::setw(9) << v[i].t.nsec << " " << std::setw(0);
        evalfile << v[i].t.nanoseconds() << " " << std::setw(0);

        // get the covariance and print it inline
        Eigen::IOFormat Inline_matrix_format(Eigen::StreamPrecision, Eigen::DontAlignCols, " ",
                                      " ", "", "", "", "");
        evalfile << v[i].cov.format(Inline_matrix_format);

        evalfile << std::endl;
    }
    evalfile.close();
    return;
}

void EvalTrajectory::WriteBoreas(const std::string& path, const poseStampedVector& v){
  std::ofstream evalfile;
  std::cout<<"Saving: "<<v.size()<<" poses to file: "<<path<<std::endl;
  evalfile.open(path);
  
  for(size_t i=0;i<v.size();i++){
    // get the Affine3d matrix from the tuple
    Eigen::MatrixXd rot((v[i].pose.linear() * Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX())).matrix());
    Eigen::MatrixXd trans(v[i].pose.matrix());
    trans.block<3,3>(0,0) = rot;
    Eigen::MatrixXd m(trans.inverse());
    // print to the file
    evalfile << static_cast<unsigned long>(std::round(v[i].t.nanoseconds()/1000.)) << " " << std::setw(0);
    assert(m.rows()== 4 && m.cols()==4);
    evalfile << MatToString(m) << std::endl;
  }
  evalfile.close();
  return;
}

void EvalTrajectory::Save(){
  std::cout << "Saving, outpout: " << par.est_output_dir << std::endl;

  if(est_vek.empty() && gt_vek.empty()){
    std::cout<<"Nothing to evaluate"<<std::endl;
    std::cerr<<"array size error. est_vek.size()="<<est_vek.size()<<", gt_vek.size()="<<gt_vek.size()<<std::endl;
    exit(0);
  }
  else if(gt_vek.empty()){
    std::cout<<"No ground truth? No problem! without gps the need of radar based localization is even larger"<<std::endl;
    boost::filesystem::create_directories(par.est_output_dir);
    std::string est_path = par.est_output_dir+DatasetToSequence(par.sequence);
    std::string est_path_tum = par.est_output_dir+ "tum_" +DatasetToSequence(par.sequence);
    std::string est_path_cov = par.est_output_dir+ "cov_" +DatasetToSequence(par.sequence);
    std::cout<<"Saving estimate poses only, no ground truth, total: "<<est_vek.size()<<" poses"<<std::endl;
    std::cout<<"To path: "<<est_path<<std::endl;
    Write(est_path,  est_vek);
    WriteTUM(est_path_tum, est_vek);
    WriteCov(est_path_cov, est_vek);
    std::string est_path_boreas = par.boreas_output_dir + par.sequence +".txt"; 
    WriteBoreas(est_path_boreas, est_vek);
    std::cout<<"Trajectory saved"<<std::endl;
    return;
    
  }else{
    One2OneCorrespondance();
  }
  std::string est_path_boreas = par.boreas_output_dir + par.sequence +".txt"; 
  WriteBoreas(est_path_boreas, est_vek);


  std::cout << "create: " << par.gt_output_dir << std::endl;
  boost::filesystem::create_directories(par.gt_output_dir);
  std::cout << "create: " << par.est_output_dir << std::endl;
  boost::filesystem::create_directories(par.est_output_dir);

  std::string gt_path  = par.gt_output_dir +DatasetToSequence(par.sequence);
  std::string gt_path_tum  = par.gt_output_dir+ "tum_" +DatasetToSequence(par.sequence);
  std::string est_path = par.est_output_dir+DatasetToSequence(par.sequence);
  std::string est_path_tum = par.est_output_dir + "tum_" + DatasetToSequence(par.sequence);
  std::string est_path_cov = par.est_output_dir + "cov_" + DatasetToSequence(par.sequence);

  std::cout<<"Saving est_vek.size()="<<est_vek.size()<<", gt_vek.size()="<<gt_vek.size()<<std::endl;
  std::cout<<"To path: \n\" "<<gt_path<<"\""<<"\n\""<<est_path<<"\""<<std::endl;

  Write(gt_path, gt_vek);
  WriteTUM(gt_path_tum, gt_vek);
  Write(est_path,  est_vek);
  WriteTUM(est_path_tum,  est_vek);
  WriteCov(est_path_cov,  est_vek);

  std::cout<<"Trajectories saved"<<std::endl;

  return;
}

Eigen::Affine3d best_fit_transform(const Eigen::MatrixXd &A, const Eigen::MatrixXd &B){

  //  Notice:
  //  1/ JacobiSVD return U,S,V, S as a vector, "use U*S*Vt" to get original Matrix;
  //  2/ matrix type 'MatrixXd' or 'MatrixXf' matters.
  //

  Eigen::Matrix4d T = Eigen::MatrixXd::Identity(4,4);
  Eigen::Vector3d centroid_A(0,0,0);
  Eigen::Vector3d centroid_B(0,0,0);
  Eigen::MatrixXd AA = A;
  Eigen::MatrixXd BB = B;
  int row = A.rows();

  for(int i=0; i<row; i++){
    centroid_A += A.block<1,3>(i,0).transpose();
    centroid_B += B.block<1,3>(i,0).transpose();
  }
  centroid_A /= std::max(row, 1);
  centroid_B /= std::max(row, 1);
  for(int i=0; i<row; i++){
    AA.block<1,3>(i,0) = A.block<1,3>(i,0) - centroid_A.transpose();
    BB.block<1,3>(i,0) = B.block<1,3>(i,0) - centroid_B.transpose();
  }

  Eigen::MatrixXd H = AA.transpose()*BB;
  Eigen::MatrixXd U;
  Eigen::VectorXd S;
  Eigen::MatrixXd V;
  Eigen::MatrixXd Vt;
  Eigen::Matrix3d R;
  Eigen::Vector3d t;

  Eigen::JacobiSVD<Eigen::MatrixXd> svd(H, Eigen::ComputeFullU | Eigen::ComputeFullV);
  U = svd.matrixU();
  S = svd.singularValues();
  V = svd.matrixV();
  Vt = V.transpose();

  R = Vt.transpose()*U.transpose();

  if (R.determinant() < 0 ){
    Vt.block<1,3>(2,0) *= -1;
    R = Vt.transpose()*U.transpose();
  }

  t = centroid_B - R*centroid_A;

  T.block<3,3>(0,0) = R;
  T.block<3,1>(0,3) = t;
  return Eigen::Affine3d(T);

}




void EvalTrajectory::One2OneCorrespondance(){

  std::cout<<"force one to one. est: "<<est_vek.size()<<", gt: "<<gt_vek.size()<<std::endl;
  poseStampedVector revised_est, revised_gt;
  poseStampedVector::iterator init_guess = gt_vek.begin();
  for(size_t i=0 ; i<est_vek.size() ; i++){
    poseStamped interp_corr;
    if(Interpolate(est_vek[i].t, interp_corr, init_guess)){
      revised_est.push_back(est_vek[i]);
      revised_gt.push_back(interp_corr);
    }
    else{
      init_guess = gt_vek.begin();//reset guess
    }
  }
  est_vek.clear();
  gt_vek.clear();
  est_vek = revised_est;
  gt_vek = revised_gt;
  std::cout<<"forced one to one. est: "<<est_vek.size()<<", gt: "<<gt_vek.size()<<std::endl;
}
bool EvalTrajectory::SearchByTime(const rclcpp::Time& t, poseStampedVector::iterator& itr){
  const double tsearch = t.seconds();
  if(gt_vek.size() <=2){
    itr = gt_vek.begin();
    return false;
  }
  poseStampedVector::iterator last = std::prev(gt_vek.end());

  for(auto &&it = itr ; itr != last; it++){
    double tprev = it->t.seconds();
    double tnext = std::next(it)->t.seconds();
    if(tprev <= tsearch && tsearch <= tnext ) {
      itr = it;
      return true;
    }
  }
  return false;
}
bool EvalTrajectory::Interpolate(const rclcpp::Time& t, poseStamped& Tinterpolated, poseStampedVector::iterator& itr){
  bool found = SearchByTime(t,itr);
  if(found){
    poseStamped Tbefore = *itr;
    poseStamped Tafter = *std::next(itr);

      Tinterpolated.pose = pose_interp(t.seconds(), Tbefore.t.seconds(), Tafter.t.seconds(),
                                               Tbefore.pose, Tafter.pose);
      Tinterpolated.t = t;
      //TODO: This should be a geometric mean instead to do the interpolation correctly: https://www.lyndonduong.com/psd-cone/
      //However, we don't have GT's covariance anyway, so we would be computing all the stuff (3x matrix sqrt) for nothing
      Tinterpolated.cov = Tbefore.cov;
    return true;
  }
  else return false;

}
Eigen::Affine3d EvalTrajectory::pose_interp(double t, double t1, double t2, Eigen::Affine3d const& aff1, Eigen::Affine3d const& aff2) {
  // assume here t1 <= t <= t2

  double alpha = 0.0;
  if (t2 != t1)
    alpha = (t - t1) / (t2 - t1);

  Eigen::Quaternion<double> rot1(aff1.linear());
  Eigen::Quaternion<double> rot2(aff2.linear());

  Eigen::Vector3d trans1 = aff1.translation();
  Eigen::Vector3d trans2 = aff2.translation();
  Eigen::Affine3d result;
  result.translation() = (1.0 - alpha) * trans1 + alpha * trans2;
  Eigen::Matrix3d R = rot1.slerp(alpha, rot2).toRotationMatrix();
  result.linear() = R;
  result.translation()(2) = 0;

  return result;
}
}

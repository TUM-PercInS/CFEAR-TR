#pragma once
#include <rclcpp/rclcpp.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>

#include <pcl_conversions/pcl_conversions.h>
#include "pcl/point_cloud.h"
#include <Eigen/Eigen>
#include <tf2_eigen/tf2_eigen.hpp>

#include "sensor_msgs/msg/point_cloud2.hpp"
#include "pcl/io/pcd_io.h"

#include <fstream>
#include "message_filters/subscriber.h"
#include "tf2_ros/message_filter.h"
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <geometry_msgs/msg/pose_stamped.hpp>

#include "pcl_conversions/pcl_conversions.h"

#include <time.h>
#include <fstream>
#include <cstdio>
#include "algorithm"
#include "map"

#include <pcl/common/transforms.h>
#include "tbv_slam/posegraph.h"
#include "cfear_radarodometry/types.h"

#include "unordered_map"
#include "cfear_radarodometry/n_scan_normal.h"
#include "alignment_checker/AlignmentQuality.h"
#include "place_recognition_radar/RadarScancontext.h"
#include "tbv_slam/utils.h"
#include "alignment_checker/AlignmentQuality.h"
#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
#include "pcl/common/transforms.h"
#include "alignment_checker/alignmentinterface.h"

/** \brief A ROS node which implements scan matching based on ndt
 * \author Daniel adolfsson
 *
 */
using namespace CFEAR_Radarodometry;
using namespace PlaceRecognitionRadar;
using CorAlignment::ScanLearningInterface;

namespace tbv_slam{
class loopclosure{
public:

  struct BaseParameters
  {
    struct DerivedSCCParameters //
    {
      size_t N_aggregate = 1 ;
      bool use_peaks = true;
      RSCManager::Parameters rsc_pars;

    };

    DerivedSCCParameters DSCCP;

    bool gt_loop = false;
    bool registration_disabled = false;

    // Verification disabld - for testing/training purposes
    bool verification_disabled = false;
    //Odometry verification
    bool verify_via_odometry = true;
    double odom_sigma_error = 0.03;
    bool visualize = true;
    bool speedup = false;

    // Verification classifier parameters
    double model_threshold = 0.8;
    bool load_trained_classifier = false;
    std::string model_training_file_load = "verification_training.txt";
    std::string model_training_file_save = "";
    bool all_candidates = true;   // Use all candidates (true) or only the one with greatest probability (false)
    std::vector<std::string> model_features = {"odom-bounds", "sc-sim", "alignment_quality"};

    //Debuging
    bool threading = true; //false;
    std::string training_data_dir = "";

    void getParametersFromRos(const rclcpp::Node::SharedPtr& param_nh) {
      param_nh->declare_parameter<double>("model_threshold", 0.8);
      param_nh->declare_parameter<bool>("load_trained_classifier", false);
      param_nh->declare_parameter<std::string>("model_training_file_load", "verification_training.txt");
      param_nh->declare_parameter<std::string>("model_training_file_save", "");
      param_nh->declare_parameter<bool>("all_candidates", true);
      param_nh->declare_parameter<std::vector<std::string>>("model_features", std::vector<std::string>{"odom-bounds", "sc-sim", "alignment_quality"});

      param_nh->declare_parameter<int>("num_candidates_from_tree", 10);
      param_nh->declare_parameter<int>("pc_num_ring", 40);
      param_nh->declare_parameter<int>("pc_num_sector", 120);
      param_nh->declare_parameter<double>("pc_max_radius", 80.0);
      param_nh->declare_parameter<double>("no_point",0.0);//-1.0);
      param_nh->declare_parameter<std::string>("desc_function", "sum");
      param_nh->declare_parameter<double>("desc_divider", 1000.0);
      param_nh->declare_parameter<int>("n_candidates", 3);
      param_nh->declare_parameter<int>("n_aggregate", 1);
      param_nh->declare_parameter<bool>("verify_via_odometry", true);
      param_nh->declare_parameter<double>("odom_sigma_error", 0.05);
      param_nh->declare_parameter<bool>("registration_disabled", false);
      param_nh->declare_parameter<bool>("verification_disabled", false);
      param_nh->declare_parameter<bool>("augment_sc", true);
      param_nh->declare_parameter<bool>("speedup", true);

      model_threshold = param_nh->get_parameter("model_threshold").as_double();
      load_trained_classifier = param_nh->get_parameter("load_trained_classifier").as_bool();
      model_training_file_load = param_nh->get_parameter("model_training_file_load").as_string();
      model_training_file_save = param_nh->get_parameter("model_training_file_save").as_string();
      all_candidates = param_nh->get_parameter("all_candidates").as_bool();
      model_features = param_nh->get_parameter("model_features").as_string_array();

      DSCCP.rsc_pars.NUM_CANDIDATES_FROM_TREE = param_nh->get_parameter("num_candidates_from_tree").as_int();
      DSCCP.rsc_pars.PC_NUM_RING = param_nh->get_parameter("pc_num_ring").as_int();
      DSCCP.rsc_pars.PC_NUM_SECTORS = param_nh->get_parameter("pc_num_sector").as_int();
      DSCCP.rsc_pars.PC_MAX_RADIUS = param_nh->get_parameter("pc_max_radius").as_double();
      DSCCP.rsc_pars.no_point = param_nh->get_parameter("no_point").as_double();
      DSCCP.rsc_pars.desc_function = param_nh->get_parameter("desc_function").as_string();
      DSCCP.rsc_pars.desc_divider = param_nh->get_parameter("desc_divider").as_double();
      DSCCP.rsc_pars.N_CANDIDATES = param_nh->get_parameter("n_candidates").as_int();
      verify_via_odometry = param_nh->get_parameter("verify_via_odometry").as_bool();
      odom_sigma_error = param_nh->get_parameter("odom_sigma_error").as_double();
      verification_disabled = param_nh->get_parameter("verification_disabled").as_bool();
      registration_disabled= param_nh->get_parameter("registration_disabled").as_bool();
      DSCCP.N_aggregate = param_nh->get_parameter("n_aggregate").as_int();
      DSCCP.rsc_pars.augment_sc = param_nh->get_parameter("augment_sc").as_bool();
      speedup = param_nh->get_parameter("speedup").as_bool();
    }

    std::string namesToString()
    {
      return Join(GetStrMap(),true);
    }

    std::string valuesToString()
    {
      return Join(GetStrMap(),false);
    }

    const std::map<std::string,std::string> GetStrMap()const{
      std::map<std::string,std::string> map = {
        {"registration_disabled",std::to_string(registration_disabled)},
        {"verification_disabled",std::to_string(verification_disabled)},
        {"verify_via_odometry",std::to_string(verify_via_odometry)},
        {"odom_sigma_error",std::to_string(odom_sigma_error)},
        {"training_data_dir",training_data_dir},
        {"Scan Context - N_aggregate",std::to_string(DSCCP.N_aggregate)},
        {"Scan Context - use_peaks",std::to_string(DSCCP.use_peaks)},
        {"model_threshold",std::to_string(model_threshold)},
        {"model_training_file_load",model_training_file_load},
        {"all_candidates",std::to_string(all_candidates)},
      };
      auto rsc_pars_map =  DSCCP.rsc_pars.GetStrMap();
      map.insert(rsc_pars_map.begin(), rsc_pars_map.end());
      return map;
    }
    const std::string ToString() const{
      std::ostringstream ss;
      auto variables = GetStrMap();
      for(auto && variable : variables)
        ss << variable.first <<", "<<variable.second << std::endl;
      return ss.str();
    }

  };

  loopclosure(std::shared_ptr<PoseGraph> graph, const BaseParameters& par, const rclcpp::Node::SharedPtr nh, const bool load_parameters_from_ros = false ) : graph_(graph), par_(par), nh_(nh) {
    if (load_parameters_from_ros) {
      par_.getParametersFromRos(nh_);
    }
    std::cout << "loop closure parameters:\n" << par_.ToString() << std::endl;
    if(par_.load_trained_classifier) {
      sli_.LoadCoefficients(par_.training_data_dir);
    }
    else {
      sli_.LoadData(par_.training_data_dir);
      sli_.FitModels();
      sli_.SaveCoefficients(par_.training_data_dir);
    }

    if(par_.threading)
      th = new std::thread(&loopclosure::LoopClosureThread, this);

    if(par_.model_training_file_load != ""){
      std::cout << "model training file: " << par_.model_training_file_load << std::endl;
      const std::string training_data_path = ament_index_cpp::get_package_share_directory("tbv_slam") + "/model_parameters/" + par_.model_training_file_load;
      const std::string coef_data_path = ament_index_cpp::get_package_share_directory("tbv_slam") + "/model_parameters/trained_loop_classifier.txt";
      if(par_.load_trained_classifier) {
        verification_classifier_.LoadCoefficients(coef_data_path);
      }
      else {
        verification_classifier_.LoadData(training_data_path);
        verification_classifier_.fit();
        verification_classifier_.SaveCoefficients(coef_data_path);
      }
    }
  }

  bool ProcessFrame();

  bool FinishedLoopClosures(); // checks if all possible loop closures were processed

protected:

  void LoopClosureThread();

  virtual bool SearchAndAddConstraint(){return false;} // return true as long as there is more to search, otherwise false

  double  Distance(RadarScans::iterator& from, RadarScans::iterator& to);

  bool Register(pcl::PointCloud<pcl::PointXYZ>::Ptr src_local, pcl::PointCloud<pcl::PointXYZ>::Ptr target_local, const Eigen::Affine3d& Tfrom, const Eigen::Affine3d& Tto, Eigen::Affine3d& Tresponse, Eigen::Matrix<double, 6, 6> &reg_cov, double& quality);

  bool RegisterLoopCandidate(const unsigned int from, const unsigned int to, Constraint3d& constraint);

  double VerifyLoopCandidate(Constraint3d& constraint);
  /*Given the estimated odometry, are these candidates reasonable loop constraints
   * Retuns the probability of being reasonable
   * <0.1 means " the poses are likely not nearby" and can be discarded p > 0.9 means there could be a loop
   * */

  void VerifyByOdometry(const unsigned int from, const unsigned int to, double& probability);

  void VerifyByAlignment(const unsigned int from, const Eigen::Affine3d& Tfrom_revised, const unsigned int to, const Eigen::Affine3d& Tfixed, std::map<std::string,double>& quality);

  double VerificationModel(std::map<std::string,double>& quality);

  Eigen::MatrixXd QualityToFeatures(std::map<std::string,double>& quality);

  void AddVerificationTrainingData(Constraint3d& constraint);

  void SaveVerificationTrainingData();

  void ApplyConstraints(std::vector<std::pair<double,Constraint3d>>& candidate_probabilities);

  /*!
   * Tguess is the guess in the global reference frame
   * Talign is response, e.g. the relative constraint T:from->to
   * reg_cov is given in the reference frame of Tfrom
   * from: moving
   * to:   fixed
   * for consistency, <from> is aquired later in time compared to <to>,
   */

  bool Register(const unsigned int from, const unsigned int to, const Eigen::Affine3d& Tfrom, const Eigen::Affine3d& Tto, Eigen::Affine3d& Talign, Eigen::Matrix<double, 6, 6> &reg_cov);

  BaseParameters par_; // Parameters

  bool odom_finished = false;

  size_t prev_size_ = 0;
  RadarScans::iterator itr_current;
  std::map<unsigned int,bool> origin_attempted_;
  std::string data_folder;
  CorAlignment::ScanLearningInterface sli_;
  CorAlignment::LogisticRegression verification_classifier_;

  std::thread *th;
  std::shared_ptr<PoseGraph> graph_;
  rclcpp::Node::SharedPtr nh_;
  bool scan_iterator_initialized_ = false;  // delay the initialization of the iterator until the first scan is in the graph
};

class ScanContextClosure : public loopclosure{
public:
  ScanContextClosure(std::shared_ptr<PoseGraph> graph, const BaseParameters& par, const rclcpp::Node::SharedPtr nh, const bool load_parameters_from_ros = false ) : loopclosure(graph, par, nh, load_parameters_from_ros ), rsc_pars(par_.DSCCP.rsc_pars), rsc_(rsc_pars){
    Todom_ = Eigen::Affine3d::Identity();
  }
  bool SearchAndAddConstraint();

  void ProcessFrame();

  pcl::PointCloud<pcl::PointXYZI>::Ptr ScansToLocalMap(RadarScans::iterator& itr);

  void CreateContext(RadarScans::iterator& itr, Eigen::Affine3d& Todom);

  // use translation uses
  void RegisterLoopCandidates();

protected:

  RSCManager::Parameters rsc_pars;
  RSCManager rsc_;
  Eigen::Affine3d Todom_;
};

}

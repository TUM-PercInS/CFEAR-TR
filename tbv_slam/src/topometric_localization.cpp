
#include <rclcpp/rclcpp.hpp>

#include <time.h>
#include <fstream>
#include <cstdio>

#include "cfear_radarodometry/types.h"
#include "tbv_slam/posegraph.h"
#include "tbv_slam/localization_visualizer.h"
#include "tbv_slam/localization_evaluation.h"
#include "tbv_slam/loopclosure.h"
#include "boost/program_options.hpp"
#include "tbv_slam/tbv_slam.h"
#include "sensor_msgs/msg/point_cloud2.hpp"

#include "cfear_radarodometry/radar_driver.h"
#include "cfear_radarodometry/odometrykeyframefuser.h"
#include "cfear_radarodometry/eval_trajectory.h"
#include "cfear_radarodometry/data_io.h"
#include "alignment_checker/alignmentinterface.h"

#include <pcl/kdtree/kdtree_flann.h>

#include <filesystem>

/** \brief A ROS node which implements robust radar slam
 * \author Daniel adolfsson
 *
 */

namespace po = boost::program_options;
using namespace tbv_slam;

typedef struct training_parameters_{
  std::string training_dir ="";
  bool save_ROC = false;
  bool disable_training = false;
}training_parameters;

class tbv_eval_parameters
{
public:
  tbv_eval_parameters() {}
  std::string dataset;
  std::string sequence;
  std::string simple_graph_path;
  std::string full_graph_path;
  std::string ref_graph_dir;
  std::string eval_output_dir;
  bool visualize;
  bool save_graph;
  bool load_graph;
  std::string graph_name;
  std::string method;

  const std::string ToString() const {
    std::ostringstream stringStream;
    stringStream << "dataset, "<<dataset<<std::endl;
    stringStream << "sequence, "<<sequence<<std::endl;
    stringStream << "simple_graph path, "<<simple_graph_path<<std::endl;
    stringStream << "eval_output dir, "<<eval_output_dir<<std::endl;
    stringStream << "visualize, "<<std::boolalpha<<visualize<<std::endl;
    stringStream << "method, "<<method<<std::endl;

    return stringStream.str();
  }

};

class radarReader
{

private:

  rclcpp::Node::SharedPtr nh_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom;
  EvalTrajectory eval;
  std::string output_dir;
  radarDriver driver;
  OdometryKeyframeFuser fuser;
  simple_graph graph;
  Eigen::Affine3d Toffset = Eigen::Affine3d::Identity();

  ScanLearningInterface scan_learner;
  training_parameters training_pars;
  std::string simple_graph_path_;

  Eigen::Affine3d readTfromFile(const std::string& filename) {
    Eigen::Matrix4d T;
    std::ifstream tf_file(filename);
    if (tf_file.is_open()) {
      for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
          tf_file >> T(i, j);
        }
      }
      tf_file.close();
      return Eigen::Affine3d(T);
    } else {
      std::cerr << "Failed to open " << filename << std::endl;
      return Eigen::Affine3d::Identity();
    }
  };

  Eigen::Affine3d csvToPose(const std::string& csv_file_path) {
    Eigen::Affine3d pose = Eigen::Affine3d::Identity();
    std::ifstream csv_file(csv_file_path);
    if (!csv_file.is_open()) {
      std::cerr << "Failed to open " << csv_file_path << std::endl;
      return pose;
    }
    std::string line;
    std::getline(csv_file, line); // Skip header
    if (!std::getline(csv_file, line)) {
      std::cerr << "CSV file does not contain data rows." << std::endl;
      return pose;
    }
    std::istringstream ss(line);
    std::vector<std::string> tokens;
    std::string token;
    while (std::getline(ss, token, ',')) {
      tokens.push_back(token);
    }
    if (tokens.size() < 10) {
      std::cerr << "CSV row does not have enough columns." << std::endl;
      return pose;
    }
    double easting = std::stod(tokens[1]);
    double northing = std::stod(tokens[2]);
    double altitude = std::stod(tokens[3]);
    double roll = std::stod(tokens[7]);
    double pitch = std::stod(tokens[8]);
    double heading = std::stod(tokens[9]);

    pose.translation() = Eigen::Vector3d(easting, northing, altitude);
    Eigen::AngleAxisd rot_z(heading, Eigen::Vector3d::UnitZ());
    Eigen::AngleAxisd rot_y(pitch, Eigen::Vector3d::UnitY());
    Eigen::AngleAxisd rot_x(roll, Eigen::Vector3d::UnitX());
    pose.linear() = (rot_x.inverse() * rot_y.inverse() * rot_z.inverse()).toRotationMatrix();
    return pose;
  }

  Eigen::Affine3d getInitialGuess(const std::string& sequence, const std::string& ref_sequence="boreas-2020-11-26-13-58") {
    std::string dataset = nh_->get_parameter("dataset").as_string();
    std::string dataset_path = ("/rosbags/" + dataset);
    std::string teach_path = dataset_path + "/" + ref_sequence + "/applanix/radar_poses.csv";
    std::string repeat_path = dataset_path + "/" + sequence + "/applanix/radar_poses.csv";
    // Read the first two rows of the CSV file and convert roll, pitch, heading to quaternion
    Eigen::Affine3d T_roll = Eigen::Affine3d::Identity();
    T_roll.linear() = Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX()).toRotationMatrix();
    Eigen::Affine3d teach_initial_pose = csvToPose(teach_path);
    Eigen::Affine3d repeat_initial_pose = csvToPose(repeat_path);
    Eigen::Affine3d m = (T_roll * teach_initial_pose.inverse() * repeat_initial_pose * T_roll);
    m(0,2) = 0; m(2,0) = 0; m(2,1) = 0; m(1,2) = 0; m(2,3) = 0; // 3d -> 2d
    return m;
  }

  bool LoadSimpleGraphFromGraph(const std::string& path, simple_graph &graph){
    std::cout << "Loading graph from: " << path << std::endl;
    try {
      std::ifstream ifs(path, std::ios::binary);
      if (!ifs.is_open()) {
        std::cerr << "Could not open file: " << path << std::endl;
        return false;
      }
      boost::archive::binary_iarchive ia(ifs);
      PoseGraphPtr graph_ptr;
      ia >> graph_ptr;
      ifs.close();
      RadarScanHandler poses = graph_ptr->GetPoses();
      for (auto pose_itr = poses.begin(); pose_itr != poses.end(); ++pose_itr) {
        RadarScan scan;
        scan = pose_itr->second;
        if (pose_itr->first == 0) {
          graph.push_back({scan, {}});
        } 
        else {
          Constraint3d constraint;
          graph_ptr->GetConstraints().FindConstraint(pose_itr->first, pose_itr->first - 1, constraint);
          graph.push_back({scan, {constraint}});
        }
      }
      std::cout << "Graph succesfully loaded from: " << path << std::endl;

      return true;
    }catch (std::exception &e) {
      std::cerr<<"Graph could not be loaded from: "<<path<<std::endl;
      return false;
    }
  }

public:

  radarReader(const rclcpp::Node::SharedPtr& nh,
              const OdometryKeyframeFuser::Parameters& odom_pars,
              const radarDriver::Parameters& rad_pars,
              const EvalTrajectory::Parameters& eval_par,
              const std::string& data_file_path,
              const training_parameters& training_par,
              const std::string& simple_graph_path = "simple_graph.sgh") : nh_(nh), driver(rad_pars, rclcpp::Node::make_shared("radar_driver"), true, true), fuser(odom_pars, rclcpp::Node::make_shared("odometry_fuser"), true, true), eval(eval_par, rclcpp::Node::make_shared("eval_trajectory"), true),output_dir(eval_par.est_output_dir), training_pars(training_par), simple_graph_path_(simple_graph_path) {

    pub_odom = nh_->create_publisher<nav_msgs::msg::Odometry>("/gt", 1000);
    std::cout<<"Loading data from: "<< data_file_path <<std::endl;

    std::unique_ptr<CFEAR_Radarodometry::DataReader> image_reader;
    const std::string dataset = nh_->get_parameter("dataset").as_string(); // needed to be able to retrieve pars from ros2 node
    if (dataset == "boreas") {
      image_reader = std::make_unique<CFEAR_Radarodometry::BoreasImageReader>(data_file_path);
    }
    else if (dataset == "oxford") {
      image_reader = std::make_unique<CFEAR_Radarodometry::OxfordImageReader>(data_file_path);
    }
    else if (dataset == "hercules") {
      image_reader = std::make_unique<CFEAR_Radarodometry::HerculesImageReader>(data_file_path);
    }
    else{
      //std::cerr << "Dataset type not recognized, using WGt reader as default." << std::endl;
      image_reader = std::make_unique<CFEAR_Radarodometry::Rosbag2WGtReader>(data_file_path);
    }
    int frame = 0;

    simple_graph simple_graph;
    std::vector<std::pair<rclcpp::Time, std::pair<RadarScan, std::vector<Constraint3d>>>> nodes;
    if (!simple_graph_path_.empty()) {
      if (simple_graph_path_.size() >= 4 && simple_graph_path_.substr(simple_graph_path_.size() - 4) == ".sgh") {
        CFEAR_Radarodometry::LoadSimpleGraph(simple_graph_path_, simple_graph);
      } else {
        LoadSimpleGraphFromGraph(simple_graph_path_, simple_graph);
      }
    }
    tbv_slam::LocalizationVis::Parameters loc_vis_pars;
    tbv_slam::LocalizationVis loc_vis(simple_graph, loc_vis_pars);
    tbv_slam::LocalizationEval loc_eval(simple_graph);
    fuser.SetReferenceGraph(simple_graph);
    std::cout << "Loaded simple graph with " << simple_graph.size() << " nodes." << std::endl;
    int nearest_node_id = 0;
    std::ofstream evalfile;
    evalfile.open(eval_par.boreas_output_dir + eval_par.sequence + ".txt");

    // Use a KD-tree to find the nearest node in the simple_graph to the current pose

    // Build a point cloud of node positions if not already built
    pcl::PointCloud<pcl::PointXYZ>::Ptr node_cloud(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::KdTreeFLANN<pcl::PointXYZ> kdtree;

    node_cloud->clear();
    int counter = 0;
    for (auto& node : simple_graph) {
      const Eigen::Vector3d pos = node.first.T.GetPose().translation();
      node_cloud->push_back(pcl::PointXYZ(pos.x(), pos.y(), pos.z()));
      counter++;
    }
    kdtree.setInputCloud(node_cloud);

    const size_t total_frames = image_reader->getTotalFrames();
    size_t current_stamp;
    cv::Mat radar_image;
    std::shared_ptr<Eigen::Affine3d> current_gt_pose = nullptr;
    Eigen::Affine3d initial_guess = Eigen::Affine3d::Identity();
    while (image_reader->getNextImageAndPose(current_stamp, radar_image, current_gt_pose))
    {
      if (frame == 0) {
        Eigen::Affine3d initial_guess = getInitialGuess(eval_par.sequence, eval_par.ref_sequence); // Boreas default
        initial_guess(0,2) = 0; initial_guess(2,0) = 0; initial_guess(2,1) = 0; initial_guess(1,2) = 0; initial_guess(2,3) = 0; // 3d -> 2d
        fuser.setInitialPose(initial_guess);
      }

      if(!rclcpp::ok())
        break;

      rclcpp::Time t(current_stamp / 1e9, current_stamp % 1000000000);
      if (current_gt_pose) {
        poseStamped stamped_gt_pose(*current_gt_pose, Covariance::Identity(), t);
        static Eigen::Affine3d Tfirst_i = current_gt_pose->inverse();
        eval.CallbackGTEigen(stamped_gt_pose);

        stamped_gt_pose.pose = Tfirst_i*stamped_gt_pose.pose;
        nav_msgs::msg::Odometry msg_odom = stamped_gt_pose.toOdomMsg();
        msg_odom.header.stamp = rclcpp::Clock{RCL_ROS_TIME}.now();
        msg_odom.header.frame_id = "world";
        pub_odom->publish(msg_odom);
      }
      auto tinit = std::chrono::system_clock::now();
      pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_filtered, cloud_filtered_peaks;
      driver.CallbackCVImage(radar_image, t, cloud_filtered, cloud_filtered_peaks);
      CFEAR_Radarodometry::timing.Document("Filtered points",cloud_filtered->size());
      Eigen::Affine3d Tcurrent;
      Covariance cov_current;

      auto current_pose = fuser.last_scan_.T.GetPose();
      if (frame == 0) {
        current_pose = initial_guess;
      }
      // Query point: current pose
      const auto& cur_t = current_pose.translation();
      pcl::PointXYZ searchPoint(cur_t.x(), cur_t.y(), cur_t.z());

      // Search for the nearest neighbor
      std::vector<int> pointIdxNKNSearch(5);
      std::vector<float> pointNKNSquaredDistance(5);

      if (kdtree.nearestKSearch(searchPoint, 5, pointIdxNKNSearch, pointNKNSquaredDistance) > 0) {
        const Eigen::Matrix3d& rot_current = current_pose.linear();
        double min_score = std::numeric_limits<double>::max();
        for (size_t i = 0; i < pointIdxNKNSearch.size(); ++i) {
          int candidate_id = pointIdxNKNSearch[i];
          const Eigen::Matrix3d& rot_node = simple_graph.at(candidate_id).first.T.GetPose().linear();
          double rot_diff = Eigen::AngleAxisd(rot_current.transpose() * rot_node).angle();
          double trans_diff = std::sqrt(pointNKNSquaredDistance[i]);
          double score = rot_diff + 0.25 * trans_diff; // You can adjust this scoring as needed
          if (score < min_score) {
            min_score = score;
            nearest_node_id = candidate_id;
          }
        }
        //nearest_node_id = pointIdxNKNSearch[0];
        fuser.SetReferenceId(nearest_node_id);
      }
      auto stamp_ns = simple_graph.at(nearest_node_id).first.stamp_;
      rclcpp::Time nearest_node_time(stamp_ns / 1e9, stamp_ns % 1000000000);

      auto t1 = std::chrono::system_clock::now();
      fuser.pointcloudCallback(cloud_filtered, cloud_filtered_peaks, Tcurrent, t, cov_current);

      if (frame == 0) {
        current_pose = initial_guess;
      }

      Eigen::MatrixXd rot_est((Tcurrent * Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX())).matrix());
      Eigen::MatrixXd trans_est((Tcurrent.matrix()));
      trans_est.block<3,3>(0,0) = rot_est;
      Eigen::MatrixXd m_est(trans_est);
      Eigen::MatrixXd rot_ref((simple_graph.at(nearest_node_id).first.T.GetPose().linear() * Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX())).matrix());
      Eigen::MatrixXd trans_ref(simple_graph.at(nearest_node_id).first.T.GetPose().matrix());
      trans_ref.block<3,3>(0,0) = rot_ref;
      Eigen::MatrixXd m_ref(trans_ref);
      Eigen::MatrixXd trans = m_est.inverse() * m_ref;
      evalfile << static_cast<unsigned long>(std::round(t.nanoseconds()/1000.)) << " " << std::setw(0);
      evalfile << std::setfill('0') << std::setw(6) << static_cast<unsigned long>(std::round(stamp_ns/1000.)) << " " << std::setw(0);
      evalfile << std::fixed << std::showpoint;
      Eigen::MatrixXd diff_matrix = trans.inverse(); //Tpose_diff.inverse().matrix();
      evalfile << MatToString(diff_matrix) << std::endl;
      
      auto t2 = std::chrono::system_clock::now();
      CFEAR_Radarodometry::timing.Document("Odometry",CFEAR_Radarodometry::ToMs(t2-t1));
      CFEAR_Radarodometry::timing.Document("Localization",CFEAR_Radarodometry::ToMs(t2-tinit));

      RadarScan last_node = fuser.last_scan_;
      last_node.Tgt = *current_gt_pose;
      last_node.has_Tgt_ = true;
      loc_eval.ProcessFrame(nearest_node_id, last_node);
      loc_vis.ProcessFrame(nearest_node_id, last_node);

      eval.CallbackESTEigen(poseStamped(Tcurrent, cov_current, t));
      auto tnow = std::chrono::system_clock::now();
      std::chrono::duration<double> d = std::chrono::duration<double, std::milli>(tnow - tinit);
      static std::chrono::duration<double> total_duration = std::chrono::duration<double>::zero();
      total_duration += d;
      std::cout<<"Frame: "<<frame<<", dur: "<<d.count()<<", avg: "<< ++frame / total_duration.count()<<std::endl;
      
    }

    evalfile.close();
    std::cout << "Finished reading bag file." << std::endl;
    loc_eval.PrintResults();
    std::cout<<fuser.GetStatus()<<std::endl;
    CFEAR_Radarodometry::timing.PresentStatistics();
    std::ofstream statistics_file;
    statistics_file.open (output_dir + "/time_statistics.txt");
    statistics_file << CFEAR_Radarodometry::timing.GetStatistics();
    statistics_file.close();
    return;
  }

  ~radarReader(){
    std::cout << "exited radarReader succesfully" << std::endl;
    return;
  }
  size_t GetSize(){return eval.GetSize();}
};


void ReadOptions(const std::vector<std::string>& args, OdometryKeyframeFuser::Parameters& par, radarDriver::Parameters& rad_par, CFEAR_Radarodometry::EvalTrajectory::Parameters& eval_par, std::string& data_file_path, training_parameters& training_par,tbv_eval_parameters& tbv_eval_par, PoseGraph::Parameters& pose_graph_par, TBVSLAM::Parameters& slam_pars, PoseGraphVis::Parameters& pose_vis_par, const std::string& dataset = "boreas"){

  std::cout << "Reading options" << std::endl;
  std::cout << "Args:";
  for (const auto& arg : args) {
    std::cout << " " << arg;
  }
  std::cout << std::endl;
  po::options_description desc{"Options"};
  desc.add_options()
      ("help,h", "Help screen")
      ("graph_name", po::value<std::string>()->default_value("simple_graph.sgh"), "graph name")
      ("ref_graph_dir", po::value<std::string>()->default_value("/rosbags/boreas/graphs/"), "path to graph directory")
      ("est_directory", po::value<std::string>()->default_value(""), "output folder of estimated trajectory")
      ("gt_directory", po::value<std::string>()->default_value(""), "output folder of ground truth trajectory")
      ("boreas_output_directory", po::value<std::string>()->default_value("/rosbags/boreas_results/localization/"), "output directory for Boreas results")
      ("sequence", po::value<std::string>()->default_value("2019-01-10-12-32-52-radar-oxford-10k"), "sequence contrained in \"bagfile\" to evaluate e.g. 2019-01-10-12-32-52-radar-oxford-10k")
      ("ref_sequence", po::value<std::string>()->default_value("2020-11-26-13-58"), "reference sequence for boreas")
      ("data_path", po::value<std::string>()->default_value("/home/daniel/rosbag/oxford-eval-sequences/2019-01-10-12-32-52-radar-oxford-10k/radar/2019-01-10-12-32-52-radar-oxford-10k.bag"), "bag file to open")
      ("output_directory", po::value<std::string>()->default_value(""), "eval_output_dir")
      ("tbv_method_name", po::value<std::string>()->default_value("TBV SLAM-8"), "tbv method name");

  po::variables_map vm;
  po::store(
    po::command_line_parser(args)
      .options(desc)
      .run(),
      vm);
  po::notify(vm);

  if (vm.count("help"))
    std::cout << desc << '\n';

  pose_graph_par.eval_manager_par.sequence = vm["sequence"].as<std::string>();
  pose_graph_par.online = true;
  tbv_eval_par.sequence = vm["sequence"].as<std::string>();
  tbv_eval_par.eval_output_dir = vm["output_directory"].as<std::string>();

  pose_graph_par.est_output_dir = vm["output_directory"].as<std::string>() + "/est";
  pose_graph_par.gt_output_dir = vm["output_directory"].as<std::string>() + "/gt";
  pose_graph_par.eval_manager_par.loop_eval_output_dir = vm["output_directory"].as<std::string>() + "/loop";

  if (vm.count("est_directory"))
    eval_par.est_output_dir = vm["est_directory"].as<std::string>();
  if (vm.count("gt_directory"))
    eval_par.gt_output_dir = vm["gt_directory"].as<std::string>();
  if (vm.count("boreas_output_directory"))
    eval_par.boreas_output_dir = vm["boreas_output_directory"].as<std::string>();
  if (vm.count("data_path"))
    data_file_path = vm["data_path"].as<std::string>();
  if (vm.count("graph_name"))
    tbv_eval_par.graph_name = vm["graph_name"].as<std::string>();
  if (vm.count("ref_graph_dir"))
    tbv_eval_par.ref_graph_dir = vm["ref_graph_dir"].as<std::string>();
  if (vm.count("sequence"))
    eval_par.sequence = vm["sequence"].as<std::string>();
  if (vm.count("ref_sequence"))
    eval_par.ref_sequence = vm["ref_sequence"].as<std::string>();

  std::cout << "Eval pars: \n" << tbv_eval_par.ToString() << std::endl;
  std::cout << "Pose graph pars: \n" << pose_graph_par.ToString() << std::endl;

  std::cout << "Output directory: " << tbv_eval_par.eval_output_dir << std::endl;
  std::cout << "Boreas output directory: " << eval_par.boreas_output_dir << std::endl;
}

class SLAMEval
{
public:
  SLAMEval(tbv_eval_parameters& eval_par, PoseGraph::Parameters& pose_graph_par, TBVSLAM::Parameters slam_pars, PoseGraphVis::Parameters& pose_vis_par):
    eval_par_(eval_par),
    pose_graph_par_(pose_graph_par),
    slam_pars_(slam_pars),
    last_config(tbv_slam::CeresLeastSquares::Parameters::ScalingParameters()) {

    graph = PoseGraphPtr(new PoseGraph(pose_graph_par));    
  }

  ~SLAMEval() {
    Save(); // Save evaluation)
    std::cout << "exited SLAMEval succesfully" << std::endl;
  }

  void Save()
  {
    CFEAR_Radarodometry::timing.PresentStatistics();
    std::ofstream statistics_file;
    statistics_file.open (eval_par_.eval_output_dir + "/time_statistics.txt");
    statistics_file << CFEAR_Radarodometry::timing.GetStatistics();
    statistics_file.close();
  }

  void updateGraphConstraintInformation(){
    std::cout << "Locking graph" << std::endl;
    graph->m_graph.lock();
    graph->par_.opt_pars.ceres_pars.scaling_pars = last_config;
    std::cout << "Unlocking graph" << std::endl;
    graph->m_graph.unlock();
  }

  tbv_eval_parameters eval_par_;
  PoseGraph::Parameters pose_graph_par_;
  TBVSLAM::Parameters slam_pars_;
  PoseGraphPtr graph;
  PoseGraphVis* vis;
  bool parameters_updated = false;
  tbv_slam::CeresLeastSquares::Parameters::ScalingParameters last_config;

};


int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  const auto init_params = rclcpp::remove_ros_arguments(argc, argv);

  OdometryKeyframeFuser::Parameters odom_pars;
  radarDriver::Parameters rad_pars;
  EvalTrajectory::Parameters eval_pars;
  std::string data_file_path;
  training_parameters training_pars;

  tbv_eval_parameters tbv_eval_par;
  PoseGraph::Parameters pose_graph_par;
  TBVSLAM::Parameters slam_pars;
  PoseGraphVis::Parameters pose_vis_par;

  auto nh = rclcpp::Node::make_shared("topometric_localization");
  nh->declare_parameter("dataset", "boreas");
  const std::string dataset = nh->get_parameter("dataset").as_string();
  ReadOptions(init_params, odom_pars, rad_pars, eval_pars, data_file_path, training_pars, tbv_eval_par, pose_graph_par, slam_pars, pose_vis_par, dataset);

  SLAMEval eval(tbv_eval_par, pose_graph_par, slam_pars, pose_vis_par);
  std::string graph_location = tbv_eval_par.ref_graph_dir + eval_pars.ref_sequence;
  radarReader reader(nh, odom_pars, rad_pars, eval_pars, data_file_path, training_pars, graph_location + "/" + tbv_eval_par.graph_name);

  std::cout << "output dir: " << eval_pars.est_output_dir << std::endl;
  std::cout << "tbv output dir: " << tbv_eval_par.eval_output_dir << std::endl;

  return 0;
}

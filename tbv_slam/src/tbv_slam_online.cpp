
#include <rclcpp/rclcpp.hpp>

#include <time.h>
#include <fstream>
#include <cstdio>

#include "cfear_radarodometry/types.h"
#include "tbv_slam/posegraph.h"
#include "tbv_slam/loopclosure.h"
#include "boost/program_options.hpp"
#include "tbv_slam/tbv_slam.h"
#include "sensor_msgs/msg/point_cloud2.hpp"

#include "cfear_radarodometry/radar_driver.h"
#include "cfear_radarodometry/odometrykeyframefuser.h"
#include "cfear_radarodometry/eval_trajectory.h"
#include "cfear_radarodometry/data_io.h"
#include "alignment_checker/alignmentinterface.h"

#define foreach BOOST_FOREACH
using namespace tbv_slam;

namespace po = boost::program_options;

class tbv_eval_parameters
{
public:
  tbv_eval_parameters() {}
  std::string input_directory;
  std::string dataset;
  std::string sequence;
  std::string simple_graph_path;
  std::string full_graph_path;
  std::string eval_output_dir;
  bool visualize;
  bool save_graph;
  bool load_graph;

  const std::string ToString() const {
    std::ostringstream stringStream;
    stringStream << "input_directory, "<<input_directory<<std::endl;
    stringStream << "dataset, "<<dataset<<std::endl;
    stringStream << "sequence, "<<sequence<<std::endl;
    stringStream << "simple_graph path, "<<simple_graph_path<<std::endl;
    stringStream << "eval_output dir, "<<eval_output_dir<<std::endl;
    stringStream << "visualize, "<<std::boolalpha<<visualize<<std::endl;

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
  std::string simple_graph_path_;
  radarDriver driver;
  OdometryKeyframeFuser fuser;
  Eigen::Affine3d Toffset = Eigen::Affine3d::Identity();

  ScanLearningInterface scan_learner;

public:

  radarReader(const rclcpp::Node::SharedPtr& nh,
              const OdometryKeyframeFuser::Parameters& odom_pars,
              const radarDriver::Parameters& rad_pars,
              const EvalTrajectory::Parameters& eval_par,
              const std::string& data_file_path,
              const PoseGraphPtr graph,
              const std::string& simple_graph_path) : nh_(nh), driver(rad_pars, rclcpp::Node::make_shared("radar_driver"),true,true), fuser(odom_pars, rclcpp::Node::make_shared("odometry_fuser"), true, true), eval(eval_par, rclcpp::Node::make_shared("eval_trajectory"), true),output_dir(eval_par.est_output_dir), simple_graph_path_(simple_graph_path) {

    pub_odom = nh_->create_publisher<nav_msgs::msg::Odometry>("/gt", 1000);
    std::cout<<"Loading bag from: "<<data_file_path<<std::endl;  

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
      //std::cerr << "Dataset not recognized, using generic rosbag reader. Make sure the bag contains the expected topics." << std::endl;
      image_reader = std::make_unique<CFEAR_Radarodometry::Rosbag2WGtReader>(data_file_path);
    }
    int frame = 0;
    std::vector<std::pair<rclcpp::Time, std::pair<RadarScan, std::vector<Constraint3d>>>> nodes;
    
    const size_t total_frames = image_reader->getTotalFrames();
    size_t current_stamp;
    cv::Mat radar_image;
    std::shared_ptr<Eigen::Affine3d> current_gt_pose = nullptr;
    while (image_reader->getNextImageAndPose(current_stamp, radar_image, current_gt_pose))    
    {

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

      auto t1 = std::chrono::system_clock::now();
      fuser.pointcloudCallback(cloud_filtered, cloud_filtered_peaks, Tcurrent, t, cov_current);
      auto t2 = std::chrono::system_clock::now();
      CFEAR_Radarodometry::timing.Document("Odometry",CFEAR_Radarodometry::ToMs(t2-t1)); 
      if(fuser.updated) {
        auto node = fuser.GetLastNode();
        nodes.emplace_back(std::make_pair(t, node));
      }
      
      eval.CallbackESTEigen(poseStamped(Tcurrent, cov_current, t));
      auto tnow = std::chrono::system_clock::now();
      std::chrono::duration<double> d = std::chrono::duration<double, std::milli>(tnow - tinit);
      static std::chrono::duration<double> total_duration = std::chrono::duration<double>::zero();
      total_duration += d;
      std::cout<<"Frame: "<<frame<<", dur: "<<d.count()<<", avg: "<< ++frame / total_duration.count()<<std::endl;
      
      for (auto pose_it = nodes.begin(); pose_it != nodes.end();) {
        poseStamped interpolated;
        if(eval.Interpolate(pose_it->first, interpolated)) {
          pose_it->second.first.Tgt = interpolated.pose;
          pose_it->second.first.has_Tgt_ = true;
          graph->AddNodeThSafe(pose_it->second);
          pose_it = nodes.erase(pose_it);
        }
        else if (nodes.size() > 1) {// happens before GT is available or if GT is not available
          graph->AddNodeThSafe(pose_it->second);
          pose_it = nodes.erase(pose_it);
        }
        else
          ++pose_it;
      }
    }
    std::cout<<fuser.GetStatus()<<std::endl;
    CFEAR_Radarodometry::timing.PresentStatistics();
    std::ofstream statistics_file;
    statistics_file.open (output_dir + "/time_statistics.txt");
    statistics_file << CFEAR_Radarodometry::timing.GetStatistics();
    statistics_file.close();
    return;
  }

  void Save(){
    eval.Save(); // must be called before ground
    poseStampedVector& vek(eval.GetGtVek());
    fuser.AddGroundTruth(vek);

    fuser.SaveGraph(simple_graph_path_);
    return;
  }

  ~radarReader(){
    Save();
    std::cout << "exited radarReader succesfully" << std::endl;
    return;
  }
  size_t GetSize(){return eval.GetSize();}
};


void ReadOptions(const std::vector<std::string>& args, OdometryKeyframeFuser::Parameters& par, radarDriver::Parameters& rad_par, CFEAR_Radarodometry::EvalTrajectory::Parameters& eval_par, std::string& data_file_path, tbv_eval_parameters& tbv_eval_par, PoseGraph::Parameters& pose_graph_par, TBVSLAM::Parameters& slam_pars, PoseGraphVis::Parameters& pose_vis_par, const std::string& dataset){

  std::cout << "Reading options" << std::endl;
  std::cout << "Args:";
  for (const auto& arg : args) {
    std::cout << " " << arg;
  }
  std::cout << std::endl;

  po::options_description desc{"Options"};
  desc.add_options()
      ("help,h", "Help screen")
      ("est_directory", po::value<std::string>()->default_value(""), "output folder of estimated trajectory")
      ("gt_directory", po::value<std::string>()->default_value(""), "output folder of ground truth trajectory")
      ("sequence", po::value<std::string>()->default_value("2020-11-26-13-58"), "sequence to be evaluated")
      ("data_path", po::value<std::string>()->default_value("/rosbags/boreas/2020-11-26-13-58"), "data file to open")
      ("input_directory", po::value<std::string>()->default_value(""), "directory of odometry sequences")
      ("output_directory", po::value<std::string>()->default_value(""), "eval_output_dir")
      ("boreas_output_directory", po::value<std::string>()->default_value("/rosbags/boreas_results/odometry/"), "output folder for Boreas dataset results")
      ("replace_cov_by_identity", po::value<bool>()->default_value(true), "use covariance sampling in the loop closure registration")
      ("simple_graph_name", po::value<std::string>()->default_value("simple_graph.sgh"), "graph path")
      ("full_graph_name", po::value<std::string>()->default_value("full_graph.pgh"), "Full graph path")
      ("save_graph", po::value<bool>()->default_value(true), "Save after loop closure")
      ("load_graph", po::value<bool>()->default_value(false), "Load the full graph")
      ("use_default_alignment_data", po::value<bool>()->default_value(true), "Load the full graph");


  po::variables_map vm;
  po::store(
    po::command_line_parser(args)
      .options(desc)
      .run(),
      vm);
  po::notify(vm);

  if (vm.count("help"))
    std::cout << desc << '\n';

  if (vm.count("help"))
    std::cout << desc << '\n';

  tbv_eval_par.input_directory = vm["input_directory"].as<std::string>();
  pose_graph_par.eval_manager_par.sequence = vm["sequence"].as<std::string>();
  pose_graph_par.online = true;
  tbv_eval_par.sequence = vm["sequence"].as<std::string>();
  tbv_eval_par.eval_output_dir = vm["output_directory"].as<std::string>();
  tbv_eval_par.simple_graph_path = tbv_eval_par.input_directory + "/" + dataset + "/graphs/" + tbv_eval_par.sequence + "/" +  vm["simple_graph_name"].as<std::string>();
  tbv_eval_par.full_graph_path = tbv_eval_par.input_directory + "/" + dataset + "/graphs/" + tbv_eval_par.sequence + "/" +  vm["full_graph_name"].as<std::string>();
  tbv_eval_par.save_graph = vm["save_graph"].as<bool>();
  tbv_eval_par.load_graph = vm["load_graph"].as<bool>();

  slam_pars.loop_pars.threading = true;

  if( vm["use_default_alignment_data"].as<bool>() ){
    slam_pars.loop_pars.training_data_dir = ament_index_cpp::get_package_share_directory("tbv_slam") + "/model_parameters/";
  }
  else{
    slam_pars.loop_pars.training_data_dir = tbv_eval_par.input_directory + "/" + dataset + "/" + tbv_eval_par.sequence + "/training" ;
  }


  slam_pars.loop_pars.visualize = tbv_eval_par.visualize = pose_vis_par.visualization_enabled_ = false;
  pose_graph_par.opt_pars.ceres_pars.scaling_pars.replace_cov_by_identity = vm["replace_cov_by_identity"].as<bool>();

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
  if (vm.count("sequence"))
    eval_par.sequence = vm["sequence"].as<std::string>();

  std::cout << "Eval pars: \n" << tbv_eval_par.ToString() << std::endl;
  std::cout << "Pose graph pars: \n" << pose_graph_par.ToString() << std::endl;

  std::cout << "Output directory: " << tbv_eval_par.eval_output_dir << std::endl;

  std::ofstream ofs(tbv_eval_par.eval_output_dir+std::string("/pars.txt")); // Write
  ofs << tbv_eval_par.ToString() << pose_graph_par.ToString() << slam_pars.ToString() << std::endl;
  ofs.close();

}

class SLAMEval
{
public:
  SLAMEval(tbv_eval_parameters& eval_par, PoseGraph::Parameters& pose_graph_par, TBVSLAM::Parameters slam_pars, PoseGraphVis::Parameters& pose_vis_par, rclcpp::Node::SharedPtr node = nullptr) :
    eval_par_(eval_par),
    pose_graph_par_(pose_graph_par),
    slam_pars_(slam_pars),
    last_config(tbv_slam::CeresLeastSquares::Parameters::ScalingParameters()) {

    graph = PoseGraphPtr(new PoseGraph(pose_graph_par));
    vis = new PoseGraphVis(graph, pose_vis_par);
    slam = new TBVSLAM(graph, slam_pars_, node, true);
    
  }

  ~SLAMEval() {
    Save(); // Save evaluation)
    std::cout << "exited SLAMEval succesfully" << std::endl;
  }

  void Finish() {
    while(rclcpp::ok() && !slam->FinishedLoopClosures()) {
      std::cout << "waiting to process all loop closures" << std::endl;
    }
  }

  void Save()
  {
    CFEAR_Radarodometry::timing.PresentStatistics();
    std::ofstream statistics_file;
    statistics_file.open (eval_par_.eval_output_dir + "/time_statistics.txt");
    statistics_file << CFEAR_Radarodometry::timing.GetStatistics();
    statistics_file.close();

    if(eval_par_.save_graph){
      std::cout << "full graph path: " << eval_par_.full_graph_path << std::endl;
      PoseGraph::SaveGraph(eval_par_.full_graph_path, graph);
    }
    graph->OutputGraph();
    graph->Align();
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
  TBVSLAM* slam ;
  bool parameters_updated = false;
  tbv_slam::CeresLeastSquares::Parameters::ScalingParameters last_config;

};


int main(int argc, char **argv)
{
  rclcpp::init(argc, argv); //, "tbv_slam", rclcpp::init_options::AnonymousName);
  const auto init_params = rclcpp::remove_ros_arguments(argc, argv);


  OdometryKeyframeFuser::Parameters odom_pars;
  radarDriver::Parameters rad_pars;
  EvalTrajectory::Parameters eval_pars;
  std::string data_file_path;

  tbv_eval_parameters tbv_eval_par;
  PoseGraph::Parameters pose_graph_par;
  TBVSLAM::Parameters slam_pars;
  PoseGraphVis::Parameters pose_vis_par;

  auto radar_reader_nh = rclcpp::Node::make_shared("tbv_slam_online");
  radar_reader_nh->declare_parameter("dataset", "boreas");
  const std::string dataset = radar_reader_nh->get_parameter("dataset").as_string(); // needed to be able to retrieve pars from ros2 node

  ReadOptions(init_params, odom_pars, rad_pars, eval_pars, data_file_path, tbv_eval_par, pose_graph_par, slam_pars, pose_vis_par, dataset);


  auto slam_node = rclcpp::Node::make_shared("tbv_slam");
  SLAMEval eval(tbv_eval_par, pose_graph_par, slam_pars, pose_vis_par, slam_node);

  radarReader reader(radar_reader_nh, odom_pars, rad_pars, eval_pars, data_file_path, eval.graph, tbv_eval_par.simple_graph_path);
  
  eval.Finish();
  std::cout << "output dir: " << eval_pars.est_output_dir << std::endl;
  std::cout << "tbv output dir: " << tbv_eval_par.eval_output_dir << std::endl;
  return 0;
}




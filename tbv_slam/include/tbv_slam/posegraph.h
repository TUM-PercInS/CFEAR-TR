#pragma once

#include "rclcpp/rclcpp.hpp"
#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
//#include "pcl_ros/point_cloud.h"

#include "stdio.h"
#include "cfear_radarodometry/types.h"
#include "tbv_slam/pose_graph_optimization.h"
#include "mutex"
#include "thread"
#include "pcl/filters/voxel_grid.h"
#include "pcl_conversions/pcl_conversions.h"
#include "pcl/common/transforms.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_eigen/tf2_eigen.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include <boost/serialization/base_object.hpp>
#include <boost/archive/binary_iarchive.hpp>
#include <boost/archive/binary_oarchive.hpp>
#include "boost/serialization/serialization.hpp"
#include <boost/serialization/export.hpp>
#include <boost/serialization/version.hpp>
#include "boost/serialization/shared_ptr.hpp"
#include "boost/archive/binary_iarchive.hpp"
#include "boost/archive/binary_oarchive.hpp"
#include "boost/serialization/map.hpp"
#include "pcl/common/io.h"
#include "pcl/filters/random_sample.h"
#include "tuple"
#include "iterator"
#include "nav_msgs/msg/path.hpp"
#include "zip.h"
#include "tbv_slam/safe_queue.h"
#include "cfear_radarodometry/eval_trajectory.h"
#include "place_recognition_radar/EvaluationManager.h"
#include "tbv_slam/ceresoptimizer.h"

namespace tbv_slam{

using namespace CFEAR_Radarodometry;
using PlaceRecognitionRadar::EvaluationManager;

class PoseGraph;
typedef std::shared_ptr<PoseGraph> PoseGraphPtr;

class PoseGraph
{
public:
  class Parameters {

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

  public:

    Parameters() {}

    bool disable_optimization = false; //mostly for debug purposes
    double Toptimize = 1.0 ;
    std::string est_output_dir = "", gt_output_dir = "";
    EvaluationManager::Parameters eval_manager_par;

    tbv_slam::PGOptimizationParameters opt_pars;
    bool online;

    const std::string ToString() const {
      std::ostringstream stringStream;
      stringStream << "disable_optimization, "<<disable_optimization<<std::endl;
      stringStream << "est_output_dir, "<<est_output_dir<<std::endl;
      stringStream << "gt_output_dir, "<<gt_output_dir<<std::endl;

      return stringStream.str();
    }

    friend class boost::serialization::access;
    template<class Archive>
    void serialize(Archive & ar, const unsigned int version)
    {
      ar & disable_optimization;
      ar & Toptimize;
      ar & est_output_dir;
      ar & gt_output_dir;
    }
  };

  PoseGraph(PoseGraph::Parameters& par);

  /******** Management ********/
  void AddSimpleGraphUnsafe(simple_graph& sg); //Thread safe

  void AddNodeThSafe(std::pair<RadarScan, std::vector<Constraint3d>>& node_constraint); //Thread safe

  void AddConstraintThSafe(const Constraint3d& constraint); //Thread safe

  void ForceOptimize(); // Instead of OptimizeThread

  bool InputQueueEmpty(){return queue_new_nodes_.empty() && queue_new_loopconstraints_.empty();}

  /****** Nodes *****/

  RadarScanHandler& GetPoses(){return nodes_;}

  Eigen::Affine3d GetPose(unsigned int id){return nodes_.GetScan(id).GetPose();}

  bool NodeExists(unsigned int id){return nodes_.NodeExists(id);}

  size_t size(){ return nodes_.size();}

  RadarScan& operator[](int index){return nodes_.Get(index)->second;}

  /********** Constraints ***************/

  ConstraintsHandler& GetConstraints(){return constraints_;}

  ConstraintsHandler GetConstraintsCopy(){return constraints_;}

  /*********** METRICS *******************/

  void UpdateStatistics(const std::pair<unsigned int,unsigned int> & guess, const Eigen::Affine3d& Tguess, const std::map<std::string,double>& quality, int guess_nr);

  /*********** Input / Output *************/

  std::string ToString();

  void SaveGraphString(const std::string& path);

  static void SaveGraph(const std::string& path, PoseGraphPtr &graph);

  static bool LoadGraph(const std::string& path, PoseGraphPtr &graph);

  static bool LoadSimpleGraph(const std::string& path, PoseGraphPtr &graph, PoseGraph::Parameters& par);

  void OutputGraph();

  Eigen::Matrix<double, 6, 6> GetCovariance(unsigned int from, unsigned int to);

  void Align();

  std::mutex m_graph;

  PoseGraph::Parameters par_;

  bool optimize = true; //false;

  EvaluationManager eval_manager; // for evaluation only

protected:

  PoseGraph() : eval_manager(EvaluationManager::Parameters()){}
  void AddNodeThread();

  void AddConstraintThread();

  void OptimizerThread();

  typedef std::pair<RadarScan,std::vector<Constraint3d>> qnode;
  SafeQueue<qnode> queue_new_nodes_;
  SafeQueue<Constraint3d> queue_new_loopconstraints_;
  RadarScanHandler nodes_; // sensor pose in world
  ConstraintsHandler constraints_; // hash to all constraints

  std::vector<std::thread*>  thread_vec;
  rclcpp::Node::SharedPtr nh_;

  bool keep_running = true, optimized = false;

  double traveled_ = 0;

  friend class PoseGraphVis;

  friend class boost::serialization::access;
  template<class Archive>
  void serialize(Archive & ar, const unsigned int version)
  {
    ar & nodes_;
    ar & constraints_;
    ar & keep_running;
    ar & par_;
  }

};


class PoseGraphVis{

public:
  class Parameters{
  public:

    Parameters() {}

    void getParametersFromRos(const rclcpp::Node::SharedPtr& nh);

    std::string optimized_map_topic_ = "map_optimized";
    std::string constraints_loop_topic_ = "loop_constraints";
    std::string constraints_odom_topic_ = "odom_constraints";
    std::string constraints_candidate_topic_ = "candidate_constraints";
    std::string constraints_gt_loop_topic_ = "gt_loop_constraints";
    std::string gt_path_topic_ = "gt_path";

    std::string world_frame = "world";

    int Tupd = 2.0;
    int skip_frames = 1;
    bool disable_odom_constraints_ = false;
    bool visualization_enabled_  = true;
    bool threading = true;
  };

  PoseGraphVis(PoseGraphPtr graph, const Parameters& par = PoseGraphVis::Parameters());

  void ProcessFrame();

  static void pubTFForPose(const std::vector<Eigen::Affine3d>& pose, const std::vector<std::string>& name, const rclcpp::Time& t);

private:

  std_msgs::msg::ColorRGBA red, green, blue;

  void VisualizeThread();

  visualization_msgs::msg::Marker CreateDefaultMarker(const std::string &ns="");

  void PublishConstraints( ConstraintsHandler& constraints, RadarScanHandler& scans);

  visualization_msgs::msg::MarkerArray ConstraintsToMarker(ConstraintType ct, ConstraintsHandler& ch,  RadarScanHandler& sh, const std_msgs::msg::ColorRGBA& color, bool absolute, bool ground_truth, const double& z_offset = 0);

  PoseGraphVis::Parameters par_;

  PoseGraphPtr graph_;
  std::thread *th;
  bool despawn_thread_ = false;
  bool force_update_ = false;

  rclcpp::Node::SharedPtr nh_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr vis_clouds, vis_gt_clouds;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_odom_constraint, pub_loop_constraint, pub_candidate_constraint, pub_text_constraint; 
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_gt_path, pub_odom_path, pub_slam_path;
  tf2_ros::TransformBroadcaster Tb;
};

void PublishMarkerArray(const std::string& topic, visualization_msgs::msg::MarkerArray& msg);

}

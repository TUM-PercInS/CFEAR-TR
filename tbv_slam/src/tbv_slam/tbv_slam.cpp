#include "tbv_slam/tbv_slam.h"
namespace tbv_slam {

TBVSLAM::TBVSLAM(PoseGraphPtr graph, const TBVSLAM::Parameters& par, const rclcpp::Node::SharedPtr nh, const bool load_parameters_from_ros) : par_(par), graph_(graph), nh_(nh)
{
  loop_closures_.push_back( std::shared_ptr<ScanContextClosure>(new ScanContextClosure(graph_, par_.loop_pars, nh_, load_parameters_from_ros)) );
}

bool TBVSLAM::ProcessFrame(const bool optimize, const bool loopclosure){
  bool still_running = false;
  if(loopclosure){
    for (auto && l : loop_closures_){
      still_running = still_running || l->ProcessFrame(); // true if anything (||) is running
    }
  }
  if(optimize){
    graph_->ForceOptimize();
  }
  return still_running;
}

bool TBVSLAM::FinishedLoopClosures() {
  rclcpp::sleep_for(std::chrono::milliseconds(1000)); // wait for any last thread operations
  return loop_closures_.front()->FinishedLoopClosures();
}

}

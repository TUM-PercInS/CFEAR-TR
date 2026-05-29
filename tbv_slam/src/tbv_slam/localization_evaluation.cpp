#include "tbv_slam/localization_evaluation.h"
namespace tbv_slam{

LocalizationEval::LocalizationEval(PoseGraphPtr graph) {
  for (const auto& itr : graph->GetPoses()) {
    ref_poses_.push_back(PoseCeresToEig(itr.second.GetPose()));
    if (itr.second.has_Tgt_) {
      ref_gt_poses_.push_back(PoseCeresToEig(itr.second.Tgt));
    }
  }
}

LocalizationEval::LocalizationEval(simple_graph simple_graph) {
  for (const auto& node : simple_graph) {
    ref_poses_.push_back(PoseCeresToEig(node.first.GetPose()));
    if (node.first.has_Tgt_) {
      ref_gt_poses_.push_back(PoseCeresToEig(node.first.Tgt));
    }
  }
}


void LocalizationEval::ProcessFrame(const int reference_node_id, RadarScan& scan){

  if (scan.has_Tgt_) {
    Eigen::Affine3d Tgt = PoseCeresToEig(scan.Tgt);
    Eigen::Affine3d T_ref_to_sensor_gt = ref_gt_poses_.at(reference_node_id).inverse() * Tgt;
    Eigen::Affine3d T_gt_in_estimated_graph = ref_poses_.at(reference_node_id) * T_ref_to_sensor_gt;
    
    Eigen::Affine3d diff = T_gt_in_estimated_graph.inverse() * scan.T.GetPose();
    sq_errors_x.emplace_back(std::pow(diff.translation().x(), 2));
    sq_errors_y.emplace_back(std::pow(diff.translation().y(), 2));
    sq_errors_transl.emplace_back(sq_errors_x.back() + sq_errors_y.back());
  }
}

void LocalizationEval::PrintResults() {
  double rmse_x = std::sqrt(std::accumulate(sq_errors_x.begin(), sq_errors_x.end(), 0.0) / sq_errors_x.size());
  double rmse_y = std::sqrt(std::accumulate(sq_errors_y.begin(), sq_errors_y.end(), 0.0) / sq_errors_y.size());
  double rmse_transl = std::sqrt(std::accumulate(sq_errors_transl.begin(), sq_errors_transl.end(), 0.0) / sq_errors_transl.size());
  std::cout << "RMSE x: " << rmse_x << ", y: " << rmse_y << ", transl: " << rmse_transl << std::endl;
}

} // namespace tbv_slam

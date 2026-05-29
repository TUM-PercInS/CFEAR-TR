#pragma once

#include "stdio.h"
#include "cfear_radarodometry/types.h"
#include "tbv_slam/pose_graph_optimization.h"
#include "tuple"
#include "iterator"
#include "cfear_radarodometry/eval_trajectory.h"
#include "tbv_slam/posegraph.h"

namespace tbv_slam{

class LocalizationEval{

public:

  LocalizationEval(PoseGraphPtr graph);
  LocalizationEval(simple_graph simple_graph);

  void ProcessFrame(const int reference_node_id, RadarScan& scan);
  void PrintResults();

private:

  std::vector<Eigen::Affine3d> ref_poses_;
  std::vector<Eigen::Affine3d> ref_gt_poses_;

  std::vector<double> sq_errors_x, sq_errors_y, sq_errors_transl;
};

}

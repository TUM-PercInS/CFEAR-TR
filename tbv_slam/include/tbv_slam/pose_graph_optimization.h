#pragma once
#include "Eigen/Core"

#include "iostream"
#include "stdio.h"
#include "rclcpp/rclcpp.hpp"
#include <iostream>
#include <fstream>
#include <string>

#include "gflags/gflags.h"
#include "glog/logging.h"
#include "cfear_radarodometry/types.h"
#include "tbv_slam/ceresoptimizer.h"
#include <memory.h>

namespace tbv_slam {

typedef enum {CeresLeastSquares_E = 0 }PoseGraphSolver;

struct PGOptimizationParameters{

  PoseGraphSolver solver;

  CeresLeastSquares::Parameters ceres_pars;

  const std::string ToString() const {return std::string();}

  friend class boost::serialization::access;
  template<class Archive>
  void serialize(Archive & ar, const unsigned int version)
  {

  }
};


}

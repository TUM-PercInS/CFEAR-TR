  #pragma once

#include <time.h>
#include <rclcpp/rclcpp.hpp>
#include "string.h"
#include "map"
#include "vector"
#include "unordered_map"
#include "tuple"
#include <numeric>
#include <chrono>

namespace CFEAR_Radarodometry {

typedef std::unordered_map<std::string, std::vector<double>> executionTimes;
typedef std::tuple<std::string, double, double, int> reports; //name, mean, variance, N samples

class statistics{
public:

  statistics();

  void Document(const std::string& name, const double& value, bool report = false);
  
  void PresentStatistics();
  
  std::string GetStatistics();
  
  private:
  
   void ComputeStatistics(std::vector<reports>& rep);
 
   executionTimes t;
};


extern statistics timing;

inline double ToMs(const std::chrono::duration<double>& dur) {
  return std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(dur).count();
}

}


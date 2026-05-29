#include "cfear_radarodometry/cfar.h"


/////////////////////////////////// CFAR Filter ////////////////////////////////////////

CFARFilter::CFARFilter(const double &false_alarm_rate,  const double &range_resolution,
                       const double &static_threshold, const double &min_distance, const double &max_distance) :
  false_alarm_rate_(false_alarm_rate), range_resolution_(range_resolution), static_threshold_(static_threshold),
  min_distance_(min_distance), max_distance_(max_distance)
{}

double CFARFilter::getCAScalingFactor(const int &window_size) const
{
  const double N = window_size;
  return  N * (std::pow(false_alarm_rate_, -1./N) - 1.);
}

double CFARFilter::getIntensity(uchar intensity, bool square_law) const
{
  if(square_law)
    return std::pow(double(intensity), 2.);

  return double(intensity);
}
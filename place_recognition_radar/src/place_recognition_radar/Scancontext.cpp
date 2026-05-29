#include "place_recognition_radar/Scancontext.h"

namespace PlaceRecognitionRadar {

Eigen::Affine3d VectorToAffine3dxyez(const std::vector<double>& vals) {
  if(vals.size() != 3)
  {
    throw std::invalid_argument("VectorToAffine3dxyez: input size error");
  }

  return Eigen::Translation<double, 3>(vals[0],vals[1],0) *
      Eigen::AngleAxis<double>(0, Eigen::Vector3d::UnitX()) *
      Eigen::AngleAxis<double>(0, Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxis<double>(vals[2], Eigen::Vector3d::UnitZ());
}
void VisualizeScanContext(Eigen::MatrixXd& M, const std::string& window_name, const bool normalize){
  cv::Mat scan_mat_cv(M.rows(), M.cols(), CV_8UC1);
  cv::eigen2cv(M, scan_mat_cv);
  if(normalize)
    cv::normalize(scan_mat_cv, scan_mat_cv, 0, 255, cv::NORM_MINMAX);
  scan_mat_cv.convertTo(scan_mat_cv, CV_8UC1);
  cv::Mat ds_scan_man_color(M.rows(),M.cols(),CV_8UC1);
  cv::applyColorMap(scan_mat_cv, ds_scan_man_color, cv::COLORMAP_JET);

  cv::namedWindow(window_name , cv::WINDOW_NORMAL);
  cv::resizeWindow(window_name , M.rows(),M.cols());
  cv::imshow(window_name, ds_scan_man_color);
}
void SaveScanContext(Eigen::MatrixXd& M, const std::string& name, const bool normalize){
  cv::Mat scan_mat_cv(M.rows(), M.cols(), CV_8UC1);
  cv::eigen2cv(M, scan_mat_cv);
  if(normalize)
    cv::normalize(scan_mat_cv, scan_mat_cv, 0, 255, cv::NORM_MINMAX);
  scan_mat_cv.convertTo(scan_mat_cv, CV_8UC1);
  cv::Mat ds_scan_man_color(M.rows(),M.cols(),CV_8UC1);
  cv::applyColorMap(scan_mat_cv, ds_scan_man_color, cv::COLORMAP_JET);
  cv::imwrite(name+".jpg", ds_scan_man_color);
}
bool CandidateDistanceCloser(candidate const& lhs, candidate const& rhs)
{
  return lhs.min_dist < rhs.min_dist;
}

void coreImportTest (void)
{
  std::cout << "scancontext lib is successfully imported." << std::endl;
} // coreImportTest


float rad2deg(float radians)
{
  return radians * 180.0 / M_PI;
}

float deg2rad(float degrees)
{
  return degrees * M_PI / 180.0;
}


float xy2theta( const float & _x, const float & _y )
{
  if ( _x >= 0 & _y >= 0)
    return (180/M_PI) * atan(_y / _x);

  if ( _x < 0 & _y >= 0)
    return 180 - ( (180/M_PI) * atan(_y / (-_x)) );

  if ( _x < 0 & _y < 0)
    return 180 + ( (180/M_PI) * atan(_y / _x) );

  if ( _x >= 0 & _y < 0)
    return 360 - ( (180/M_PI) * atan((-_y) / _x) );

  return 0;
} // xy2theta


Eigen::MatrixXd circshift( Eigen::MatrixXd &_mat, int _num_shift )
{
  // shift columns to right direction
  assert(_num_shift >= 0);

  if( _num_shift == 0 )
  {
    Eigen::MatrixXd shifted_mat( _mat );
    return shifted_mat; // Early return
  }

  Eigen::MatrixXd shifted_mat = Eigen::MatrixXd::Zero( _mat.rows(), _mat.cols() );
  for ( int col_idx = 0; col_idx < _mat.cols(); col_idx++ )
  {
    int new_location = (col_idx + _num_shift) % _mat.cols();
    shifted_mat.col(new_location) = _mat.col(col_idx);
  }

  return shifted_mat;

} // circshift


std::vector<float> eig2stdvec( Eigen::MatrixXd _eigmat )
{
  std::vector<float> vec( _eigmat.data(), _eigmat.data() + _eigmat.size() );
  return vec;
} // eig2stdvec


double SCManager::distDirectSC ( Eigen::MatrixXd &_sc1, Eigen::MatrixXd &_sc2 )
{
  int num_eff_cols = 0; // i.e., to exclude all-nonzero sector
  double sum_sector_similarity = 0;
  for ( int col_idx = 0; col_idx < _sc1.cols(); col_idx++ )
  {
    Eigen::VectorXd col_sc1 = _sc1.col(col_idx);
    Eigen::VectorXd col_sc2 = _sc2.col(col_idx);

    if( col_sc1.norm() == 0 | col_sc2.norm() == 0 )
      continue; // don't count this sector pair.

    double sector_similarity = col_sc1.dot(col_sc2) / (col_sc1.norm() * col_sc2.norm());

    sum_sector_similarity = sum_sector_similarity + sector_similarity;
    num_eff_cols = num_eff_cols + 1;
  }
  num_eff_cols = std::max(num_eff_cols,1);
  double sc_sim = sum_sector_similarity / num_eff_cols;
  return 1.0 - sc_sim;

} // distDirectSC


int SCManager::fastAlignUsingVkey( Eigen::MatrixXd & _vkey1, Eigen::MatrixXd & _vkey2)
{
  int argmin_vkey_shift = 0;
  double min_veky_diff_norm = 10000000;
  for ( int shift_idx = 0; shift_idx < _vkey1.cols(); shift_idx++ )
  {
    Eigen::MatrixXd vkey2_shifted = circshift(_vkey2, shift_idx);

    Eigen::MatrixXd vkey_diff = _vkey1 - vkey2_shifted;

    double cur_diff_norm = vkey_diff.norm();
    if( cur_diff_norm < min_veky_diff_norm )
    {
      argmin_vkey_shift = shift_idx;
      min_veky_diff_norm = cur_diff_norm;
    }
  }

  return argmin_vkey_shift;

} // fastAlignUsingVkey


std::pair<double, int> SCManager::distanceBtnScanContext( Eigen::MatrixXd &_sc1, Eigen::MatrixXd &_sc2 )
{
  // 1. fast align using variant key (not in original IROS18)
  Eigen::MatrixXd vkey_sc1 = makeSectorkeyFromScancontext( _sc1 );
  Eigen::MatrixXd vkey_sc2 = makeSectorkeyFromScancontext( _sc2 );
  int argmin_vkey_shift = fastAlignUsingVkey( vkey_sc1, vkey_sc2 );

  const int SEARCH_RADIUS = round( 0.5 * SEARCH_RATIO * _sc1.cols() ); // a half of search range
  std::vector<int> shift_idx_search_space { argmin_vkey_shift };
  for ( int ii = 1; ii < SEARCH_RADIUS + 1; ii++ )
  {
    shift_idx_search_space.push_back( (argmin_vkey_shift + ii + _sc1.cols()) % _sc1.cols() );
    shift_idx_search_space.push_back( (argmin_vkey_shift - ii + _sc1.cols()) % _sc1.cols() );
  }
  std::sort(shift_idx_search_space.begin(), shift_idx_search_space.end());

  // 2. fast columnwise diff
  int argmin_shift = 0;
  double min_sc_dist = 10000000;
  for ( int num_shift: shift_idx_search_space )
  {
    Eigen::MatrixXd sc2_shifted = circshift(_sc2, num_shift);
    double cur_sc_dist = distDirectSC( _sc1, sc2_shifted );
    if( cur_sc_dist < min_sc_dist )
    {
      argmin_shift = num_shift;
      min_sc_dist = cur_sc_dist;
    }
  }

  return std::make_pair(min_sc_dist, argmin_shift);

} // distanceBtnScanContext

Eigen::MatrixXd SCManager::makeRingkeyFromScancontext( Eigen::MatrixXd &_desc )
{
  /*
     * summary: rowwise mean vector
    */
  Eigen::MatrixXd invariant_key(_desc.rows(), 1);
  for ( int row_idx = 0; row_idx < _desc.rows(); row_idx++ )
  {
    Eigen::MatrixXd curr_row = _desc.row(row_idx);
    invariant_key(row_idx, 0) = curr_row.mean();
  }

  return invariant_key;
} // SCManager::makeRingkeyFromScancontext


Eigen::MatrixXd SCManager::makeSectorkeyFromScancontext( Eigen::MatrixXd &_desc )
{
  /*
     * summary: columnwise mean vector
    */
  Eigen::MatrixXd variant_key(1, _desc.cols());
  for ( int col_idx = 0; col_idx < _desc.cols(); col_idx++ )
  {
    Eigen::MatrixXd curr_col = _desc.col(col_idx);
    variant_key(0, col_idx) = curr_col.mean();
  }

  return variant_key;
} // SCManager::makeSectorkeyFromScancontext

} // namespace PlaceRecognitionRadar

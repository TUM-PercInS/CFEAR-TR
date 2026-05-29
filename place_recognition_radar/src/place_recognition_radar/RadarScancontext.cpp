#include "place_recognition_radar/RadarScancontext.h"

namespace PlaceRecognitionRadar
{

static float deg2rad(float degrees)
{
  return degrees * M_PI / 180.0;
}

RSCManager::RSCManager(const RSCManager::Parameters& pars) : par(pars)
{

  // Set Parent class Scan Context parameters
  this->PC_NUM_RING = par.PC_NUM_RING;
  this->PC_NUM_SECTOR = par.PC_NUM_SECTORS;
  this->SEARCH_RATIO = par.SEARCH_RATIO;
  this->NUM_CANDIDATES_FROM_TREE = par.NUM_CANDIDATES_FROM_TREE;
  this->N_candidates = par.N_CANDIDATES;
  this->PC_MAX_RADIUS = par.PC_MAX_RADIUS;
  this->PC_UNIT_SECTORANGLE = 360.0 / double(par.PC_NUM_SECTORS);
  this->PC_UNIT_RINGGAP = par.PC_MAX_RADIUS / double(par.PC_NUM_RING);

}

Eigen::MatrixXd RSCManager::MakeRadarCloudContext(pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud)
{

  int num_pts_scan_down = cloud->points.size();

  // main
  const int NO_POINT = -1000;
  Eigen::MatrixXd desc = NO_POINT * Eigen::MatrixXd::Ones(PC_NUM_RING, PC_NUM_SECTOR);
  Eigen::MatrixXd bin_count = Eigen::MatrixXd::Ones(PC_NUM_RING, PC_NUM_SECTOR);
  std::unordered_map<std::string,std::vector<SCPointType>> pnt_map;

  SCPointType pt;
  float azim_angle, azim_range; // wihtin 2d plane
  int ring_idx, sctor_idx;
  for (int pt_idx = 0; pt_idx < num_pts_scan_down; pt_idx++)
  {
    pt.x = cloud->points[pt_idx].x;
    pt.y = cloud->points[pt_idx].y;
    pt.intensity = cloud->points[pt_idx].intensity;

    // xyz to ring, sector
    azim_range = sqrt(pt.x * pt.x + pt.y * pt.y);
    azim_angle = xy2theta(pt.x, pt.y);

    // if range is out of roi, pass
    if( azim_range > PC_MAX_RADIUS )
      continue;

    ring_idx = std::max( std::min( PC_NUM_RING, int(ceil( (azim_range / PC_MAX_RADIUS) * PC_NUM_RING )) ), 1 );
    sctor_idx = std::max( std::min( PC_NUM_SECTOR, int(ceil( (azim_angle / 360.0) * PC_NUM_SECTOR )) ), 1 );

    if(desc(ring_idx-1, sctor_idx-1) == NO_POINT)
      desc(ring_idx-1, sctor_idx-1) = pt.intensity;
    else{
      if(par.desc_function == "sum")
          desc(ring_idx-1, sctor_idx-1) += pt.intensity;
      else if(par.desc_function == "max")
          desc(ring_idx-1, sctor_idx-1) = std::max(desc(ring_idx-1, sctor_idx-1), (double)pt.intensity);
      else{
        std::cout << "Not a valid descriptor function!" << std::endl;
        exit(0);
      }
    }

    bin_count(ring_idx-1, sctor_idx-1)++;
  }
  double max_bin = 1;
  double max_intensity = 1;

  // Divison before no_point check, thus no_point is not set
  desc = desc / par.desc_divider;

  // reset no points to zero (for cosine dist later), and find max_bind value
  for ( int row_idx = 0; row_idx < desc.rows(); row_idx++ ){
    for ( int col_idx = 0; col_idx < desc.cols(); col_idx++ ){
      if( desc(row_idx, col_idx) == NO_POINT )
        desc(row_idx, col_idx) = par.no_point;
      if( max_bin < bin_count(row_idx, col_idx) )
        max_bin = bin_count(row_idx, col_idx);
      if( max_intensity < desc(row_idx, col_idx) )
        max_intensity = desc(row_idx, col_idx);
    }
  }

  return desc;
}

void RSCManager::makeAndSaveScancontextAndKeys(Eigen::MatrixXd& sc, const Eigen::Affine3d& Todom)
{
  Eigen::MatrixXd ringkey = makeRingkeyFromScancontext(sc);
  Eigen::MatrixXd sectorkey = makeSectorkeyFromScancontext(sc);
  std::vector<float> polarcontext_invkey_vec = eig2stdvec(ringkey);

  polarcontexts_.push_back(sc);
  polarcontext_invkeys_.push_back(ringkey);
  polarcontext_invkeys_mat_.push_back(polarcontext_invkey_vec);

  current_and_augments_ = { {polarcontexts_.back(), polarcontext_invkeys_.back(), polarcontext_invkeys_mat_.back(), Eigen::Affine3d::Identity()} };

  ExcludeAndUpdateLikelihood(Todom);
}

void RSCManager::makeAndSaveScancontextAndKeysRadarCloud(pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud, const Eigen::Affine3d& Todom)
{
  Eigen::MatrixXd sc = MakeRadarCloudContext(cloud);
  makeAndSaveScancontextAndKeys(sc, Todom); // Create and Save scan context for non-agumented scan

  if(par.augment_sc)
  {
    auto augments_vek = std::vector<std::vector<double>>( { {0.0, -2.0, 0.0}, {0.0, 2.0, 0.0}, {0.0, -4.0, 0.0}, {0.0, 4.0, 0.0} } ); // Augmentations
    for(auto && augment : augments_vek)
    {
      pcl::PointCloud<pcl::PointXYZI>::Ptr augmented(new pcl::PointCloud<pcl::PointXYZI>());
      Eigen::Affine3d Tperturbation(VectorToAffine3dxyez(augment));
      pcl::transformPointCloud( *cloud, *augmented,  Tperturbation);
      Eigen::MatrixXd sc = MakeRadarCloudContext(augmented);
      Eigen::MatrixXd ringkey = makeRingkeyFromScancontext(sc);
      Eigen::MatrixXd sectorkey = makeSectorkeyFromScancontext(sc);
      std::vector<float> polarcontext_invkey_vec = eig2stdvec(ringkey);
      current_and_augments_.push_back( {sc, ringkey, polarcontext_invkey_vec, Tperturbation} );
    }
  }
}
void RSCManager::ExcludeAndUpdateLikelihood(const Eigen::Affine3d& Todom){

  odom_poses_.push_back(Todom); //Save current pose

  if(odom_poses_.size() <=2){ //Determine recent scans to exclude;
    NUM_EXCLUDE_RECENT = 2;
  }
  else{
    double distance = 0.0;
    NUM_EXCLUDE_RECENT = 0;
    Eigen::Affine3d Tprev = odom_poses_.back();
    for(int i = odom_poses_.size()-1 ; i >= 0 && distance < DISTANCE_EXCLUDE_RECENT ; i--){
      distance = distance + (Tprev.inverse()*odom_poses_[i]).translation().norm();;
      Tprev = odom_poses_[i];
      NUM_EXCLUDE_RECENT++;
    }
  }
  //Calculate odometry similarity scores
  Eigen::Vector3d tprev = Todom.translation();
  double odom_trav_distance = 0;

  const int idx_current = odom_poses_.size() -1;
  odom_similarity.clear();
  odom_similarity.resize(idx_current);
  for(int i = idx_current -1  ; i >= 0 ; i--){
    const Eigen::Vector3d t_i = odom_poses_[i].translation();
    odom_trav_distance += (tprev - t_i).norm();
    tprev = t_i;
    const double odom_est_distance = (Todom.translation() - t_i).norm(); // distance between poses... according to odometry at least
    const double error = std::max(odom_est_distance - 5.0 ,0.0); // if within 5 meters, always considered scans "nearby"
    const double rel_error = error/odom_trav_distance;
    const double probability = exp(-rel_error*rel_error/(2*par.odom_sigma_error*par.odom_sigma_error)); // helps reject VERY unlikely candidates
    const double similarity = 1.0 - probability;
    odom_similarity[i] = similarity;
  }
}

inline double  RSCManager::L2norm(const std::vector<float>& v1, const std::vector<float>& v2){
  float l2 = 0;
  for(int i = 0 ; i < v1.size() ; i++){
    const double err = (v1[i]-v2[i]);
    l2 += err*err;
  }
  return l2;
}
void RSCManager::OdometryNNSearch(std::vector<size_t>& candidate_indexes, const std::vector<float>& current_key){

  std::vector<float> curr_key = current_key;
  curr_key.push_back(0.0);
  const int idx_current = polarcontext_invkeys_mat_.size() - 1;
  KeyMat polarcontext_invkeys_to_search;
  std::vector<size_t> search_to_candidate;
  for(int idx = 0 ; idx < idx_current -1 - NUM_EXCLUDE_RECENT ; idx++){
    const double sim = odom_similarity[idx];
    polarcontext_invkeys_to_search.push_back(polarcontext_invkeys_mat_[idx]);
    polarcontext_invkeys_to_search.back().push_back(10*sim);
    search_to_candidate.push_back(idx); //Save for conversion from subset-inddx to full-set-index
  }
  std::vector<std::pair<double,int>> dist_idx_vek;
  for(int i = 0 ; i < polarcontext_invkeys_to_search.size() ; i++){ // compute l2 norm and insert sorted
    auto cand = std::make_pair(L2norm(curr_key,polarcontext_invkeys_to_search[i]), (int)search_to_candidate[i]);
    auto it = std::lower_bound(dist_idx_vek.cbegin(), dist_idx_vek.cend(), cand); //1
    dist_idx_vek.insert(it, cand);
  }
  for(int i = 0 ; i < dist_idx_vek.size() && i < NUM_CANDIDATES_FROM_TREE ; i++ ){
    candidate_indexes.push_back(dist_idx_vek[i].second);
  }
}

std::vector<candidate> RSCManager::detectLoopClosureID(double& min_dist_ref)
{
  if( polarcontext_invkeys_mat_.size() < NUM_EXCLUDE_RECENT + 1)
  {
    return std::vector<candidate>(); // Early return
  }

  std::vector<candidate> similar_candidates;
  for(auto &&  query : current_and_augments_){ // search over all augmentations
    std::vector<size_t> candidate_indices;
    OdometryNNSearch(candidate_indices,  query.ring_key_std);

    for ( size_t candidate_iter_idx = 0; candidate_iter_idx < candidate_indices.size() ; candidate_iter_idx++ ) // Search over all similar (ring-key l2 norm) loop candidates
    {
      const int cand_idx = candidate_indices[candidate_iter_idx];
      Eigen::MatrixXd polarcontext_candidate = polarcontexts_[cand_idx];
      std::pair<double, int> sc_dist_result = distanceBtnScanContext( query.desc, polarcontext_candidate );

      const double candidate_dist_odom = odom_similarity[cand_idx];
      const double candidate_dist_sc = sc_dist_result.first;
      const double candidate_dist = candidate_dist_sc + candidate_dist_odom;
      const int candidate_argmin_shift = sc_dist_result.second;
      const float candidate_align = deg2rad(sc_dist_result.second * PC_UNIT_SECTORANGLE);
      similar_candidates.push_back({candidate_dist, candidate_dist_sc, candidate_dist_odom, candidate_align, cand_idx, candidate_argmin_shift, query.Toffset});
      std::sort(similar_candidates.begin(), similar_candidates.end(), CandidateDistanceCloser);

      if(similar_candidates.size() > N_candidates)
        similar_candidates.erase(similar_candidates.end() - 1);
    }
  }

  if (similar_candidates.empty()) {
    return std::vector<candidate>();
  }
  std::vector<candidate> output_candidates;
  for(auto itr = similar_candidates.begin() ; itr != similar_candidates.end() ; itr++)
  {
    output_candidates.push_back(*itr);

    if (this->par.desc_plot)
    {
      Eigen::MatrixXd& cand_dc = polarcontexts_[ itr->nn_idx ];
      Eigen::MatrixXd cand_dc_shift = circshift(cand_dc,itr->argmin_shift);
      VisualizeScanContext(cand_dc_shift, "candidate");
      cv::waitKey(0);
    }
  }
  min_dist_ref = similar_candidates.front().min_dist;
  return output_candidates;

} // RSCManager::detectLoopClosureID

}


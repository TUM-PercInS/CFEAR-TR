#include "alignment_checker/AlignmentQuality.h"
namespace CorAlignment {



/////**************** CORAL Quality ******************////////

void CorAlRadarQuality::GetNearby(const pcl::PointXY& query, Eigen::MatrixXd& nearby_src, Eigen::MatrixXd& nearby_ref, Eigen::MatrixXd& merged){
    std::vector<int> pointIdxRadiusSearch_src, pointIdxRadiusSearch_ref;
    std::vector<float> pointRadiusSquaredDistance_src, pointRadiusSquaredDistance_ref;
    int nr_nearby_src = kd_src.radiusSearch(query, par_.radius, pointIdxRadiusSearch_src, pointRadiusSquaredDistance_src);
    int nr_nearby_ref = kd_ref.radiusSearch(query, par_.radius, pointIdxRadiusSearch_ref, pointRadiusSquaredDistance_ref);
    nearby_src.resize(nr_nearby_src,2);
    nearby_ref.resize(nr_nearby_ref,2);
    merged.resize(nr_nearby_ref + nr_nearby_src,2);
    int tot = 0;
    for(std::size_t i = 0; i < pointIdxRadiusSearch_src.size (); i++){
        nearby_src(i,0) = src_pcd->points[pointIdxRadiusSearch_src[i]].x;
        nearby_src(i,1) = src_pcd->points[pointIdxRadiusSearch_src[i]].y;
        merged.block<1,2>(tot++,0) = nearby_src.block<1,2>(i,0);
    }
    for(std::size_t i = 0; i < pointIdxRadiusSearch_ref.size (); i++){
        nearby_ref(i,0) = ref_pcd->points[pointIdxRadiusSearch_ref[i]].x;
        nearby_ref(i,1) = ref_pcd->points[pointIdxRadiusSearch_ref[i]].y;
        merged.block<1,2>(tot++,0) = nearby_ref.block<1,2>(i,0);
    }
}
bool CorAlRadarQuality::Covariance(Eigen::MatrixXd& x, Eigen::Matrix2d& cov, Eigen::Vector2d& mean){ //mean already subtracted from x
    //Compute and subtract mean
    if(x.rows() <= 2)
        return false;

    mean = x.colwise().mean();

    for(int i=0;i<x.rows();i++) // subtract mean
        x.block<1,2>(i,0) = x.block<1,2>(i,0) - mean.transpose();

    Eigen::Matrix2d covSum = x.transpose()*x;
    float n = x.rows();
    cov = covSum*1.0/(n-1.0);
    Eigen::JacobiSVD<Eigen::Matrix2d> svd(cov.block<2,2>(0,0));

    return true;//cond < 100000;
}

bool CorAlRadarQuality::ComputeEntropy(const Eigen::Matrix2d& cov_sep, const Eigen::Matrix2d& cov_joint, int index){

    double det_j = cov_joint.determinant();
    double det_s = cov_sep.determinant();
    if(isnanl(det_s) || isnanl(det_j))
        return false;

    const double sep_entropy =  1.0/2.0*log(2.0*M_PI*exp(1.0)*det_s+0.00000001);
    const double joint_entropy = 1.0/2.0*log(2.0*M_PI*exp(1.0)*det_j+0.00000001);

    if( isnan(sep_entropy) || isnan(joint_entropy) )
        return false;
    else{
        sep_res_[index] = sep_entropy;
        joint_res_[index] = joint_entropy;
        return true;
    }
}
CorAlRadarQuality::CorAlRadarQuality(std::shared_ptr<PoseScan> ref, std::shared_ptr<PoseScan> src,  const AlignmentQuality::parameters& par, const Eigen::Affine3d Toffset)  : AlignmentQuality(src, ref, par, Toffset)
{
    auto src_kstrong_structured = std::dynamic_pointer_cast<kstrongStructuredRadar>(src);
    auto ref_kstrong_structured = std::dynamic_pointer_cast<kstrongStructuredRadar>(ref);

    auto src_pcd_entropy = src->GetCloudCopy(src->GetAffine()*Toffset);
    auto ref_pcd_entropy = ref->GetCloudCopy(ref->GetAffine());


    assert(ref_pcd_entropy != NULL && src_pcd_entropy !=NULL);

    std::vector<double> src_i,ref_i;

    src_pcd = pcl3dto2d(src_pcd_entropy, src_i);
    ref_pcd = pcl3dto2d(ref_pcd_entropy, ref_i);
    sep_intensity_.insert( sep_intensity_.end(),src_i.begin(),src_i.end() );
    sep_intensity_.insert( sep_intensity_.end(),ref_i.begin(),ref_i.end() );

    kd_src.setInputCloud(src_pcd);
    kd_ref.setInputCloud(ref_pcd);

    const size_t merged_size = src_pcd->size() + ref_pcd->size();
    assert(src_pcd->size() > 0 && ref_pcd->size()>0);


    sep_res_.resize(merged_size, 100.0);
    sep_valid.resize(merged_size, false);
    joint_res_.resize(merged_size, 100.0);
    diff_res_.resize(merged_size, 100.0);
    covs_sep_.resize(merged_size);
    cov_joint_.resize(merged_size);
    means_sep_.resize(merged_size);
    means_joint_.resize(merged_size);

    int index = -1;
    for (auto && searchPoint : src_pcd->points){
        index++;
        Eigen::MatrixXd msrc, mref, mjoint;
        GetNearby(searchPoint, msrc, mref, mjoint);
        if(mref.rows() < overlap_req_)
            continue;

        if( Covariance(msrc, covs_sep_[index], means_sep_[index]) && Covariance(mjoint, cov_joint_[index], means_joint_[index]) ){
            sep_valid[index] = ComputeEntropy(covs_sep_[index], cov_joint_[index], index);
        }
    }

    for (auto && searchPoint : ref_pcd->points){
        index++;
        Eigen::MatrixXd msrc, mref, mjoint;
        GetNearby(searchPoint, msrc, mref, mjoint);
        if(msrc.rows() < overlap_req_){
            continue;
        }

        if( Covariance(mref, covs_sep_[index], means_sep_[index]) && Covariance(mjoint, cov_joint_[index],means_joint_[index]) ){
            sep_valid[index] = ComputeEntropy(covs_sep_[index], cov_joint_[index], index);
        }
    }
    for (int i=0;i<sep_res_.size();i++){
        if(sep_valid[i]){
            const double w = par.weight_res_intensity ? sep_intensity_[i] : 1.0;
            w_sum_ += w;
            joint_res_[i] = w*joint_res_[i];
            sep_res_[i] = w*sep_res_[i];
            diff_res_[i] = joint_res_[i] - sep_res_[i];
            joint_ += joint_res_[i]; sep_ += sep_res_[i];
            count_valid++;
        }
    }


    if(count_valid > 0){
        sep_ /=w_sum_;
        joint_ /=w_sum_;
        diff_ = joint_ - sep_;
    }

    overlap_  = count_valid/((double)merged_size);
    if (overlap_ < 0.1){
        quality_ = {joint_, sep_, (par.output_overlap ? overlap_ : 0.0)}; 
        valid_ = false;
    }
    else {
        quality_ = {joint_, sep_,  (par.output_overlap ? overlap_ : 0.0)}; 
        valid_ = true;
    }

    //Assign entrpy values
    index = 0;
    for (auto && p : src_pcd_entropy->points)  // asign entropy
        p.intensity = sep_res_[index]; // set intensity
    for (auto && p : ref_pcd_entropy->points)  // asign entropy
        p.intensity = sep_res_[index++]; // set intensity

    merged_entropy = pcl::PointCloud<pcl::PointXYZI>::Ptr(new pcl::PointCloud<pcl::PointXYZI>());
    *merged_entropy += *src_pcd_entropy;
    *merged_entropy += *ref_pcd_entropy;

    for (int i = 0; i < merged_entropy->size();i++)
        merged_entropy->points[i].intensity = diff_res_[i]; // set intensity
    if(par_.visualize){
        AlignmentQualityPlot::PublishCloud("/coral_src",    src_pcd_entropy, Eigen::Affine3d::Identity(), "coral_world");
        AlignmentQualityPlot::PublishCloud("/coral_ref",    ref_pcd_entropy, Eigen::Affine3d::Identity(), "coral_world");
        AlignmentQualityPlot::PublishCloud("/coral_merged", merged_entropy,  Eigen::Affine3d::Identity(), "coral_world");
    }
}

/////**************** End of CORAL Quality ******************////////

std::vector<double> p2pQuality::GetQualityMeasure(){

    //Calculate the mean of all the residuals
    int residuals_size = residuals_.size();
    if(residuals_size  == 0)
        return {0, 0, 0};

    double means = 0;
    for(int i=0; i<residuals_size; i++){
        means += residuals_[i];
    }
    means = means/double(residuals_size);
    return {means, 0, 0};
}

p2pQuality::p2pQuality(std::shared_ptr<PoseScan> ref, std::shared_ptr<PoseScan> src,  const AlignmentQuality::parameters& par, const Eigen::Affine3d Toffset) : AlignmentQuality(src, ref, par, Toffset){

    //Transform into "world" frame and than into frame of "ref"
    const Eigen::Affine3d Tsrc = src->GetAffine();
    const Eigen::Affine3d Tref = ref->GetAffine();
    const Eigen::Affine3d Tchange = Tref.inverse()*Tsrc*Toffset;
    pcl::PointCloud<pcl::PointXYZI>::Ptr src_cld = src->GetCloudCopy(Tchange);//get cloud and also change reference frame to ref
    pcl::PointCloud<pcl::PointXYZI>::Ptr ref_cld = ref->GetCloudNoCopy();
    //Build kd tree for fast neighbor search
    kdtree_.setInputCloud(ref_cld); // ref cloud

    //Calculate the sqaured distances for all 'p' in the point cloud

    for(auto && p : src_cld->points){
        std::vector<float> pointRadiusSquaredDistance;
        std::vector<int> pointIdxRadiusSearch;
        const double radius = par_.radius;
        kdtree_.setSortedResults(true);

        if ( kdtree_.radiusSearch (p, radius, pointIdxRadiusSearch, pointRadiusSquaredDistance) > 0){
            residuals_.push_back(pointRadiusSquaredDistance[0]);
        }
    }
}


keypointRepetability::keypointRepetability(std::shared_ptr<PoseScan> ref, std::shared_ptr<PoseScan> src,  const AlignmentQuality::parameters& par, const Eigen::Affine3d Toffset) : AlignmentQuality(src, ref, par, Toffset){

    //Transform into "world" frame and than into frame of "ref"
    const Eigen::Affine3d Tsrc = src->GetAffine();
    const Eigen::Affine3d Tref = ref->GetAffine();
    const Eigen::Affine3d Tchange = Tref.inverse()*Tsrc*Toffset;
    pcl::PointCloud<pcl::PointXYZI>::Ptr src_cld = src->GetCloudCopy(Tchange);//get cloud and also change reference frame to ref
    pcl::PointCloud<pcl::PointXYZI>::Ptr ref_cld = ref->GetCloudNoCopy();

    kdtree_ref_.setInputCloud(ref_cld); // ref cloud

    //Calculate the sqaured distances for all 'p' in the point cloud
    double absolute_repeatable_keypoints = 0.0; // within a tolerance radius
    for(auto && p : src_cld->points){
        std::vector<float> pointRadiusSquaredDistance;
        std::vector<int> pointIdxRadiusSearch;
        const double radius = par_.radius;
        kdtree_ref_.setSortedResults(true);

        if ( kdtree_ref_.radiusSearch (p, radius, pointIdxRadiusSearch, pointRadiusSquaredDistance) > 0){
            absolute_repeatable_keypoints ++;
        }
    }
    const double nr_keypoints = src_cld->points.size();
    const double relative_repeatable_keypoints = absolute_repeatable_keypoints/nr_keypoints;
    quality_ = {relative_repeatable_keypoints, absolute_repeatable_keypoints, nr_keypoints};


}

CFEARQuality::CFEARQuality(std::shared_ptr<PoseScan> ref, std::shared_ptr<PoseScan> src,  const AlignmentQuality::parameters& par, const Eigen::Affine3d Toffset)  : AlignmentQuality(src, ref, par, Toffset){
    auto CFEAR_src = std::dynamic_pointer_cast<CFEARFeatures>(src);
    auto CFEAR_ref = std::dynamic_pointer_cast<CFEARFeatures>(ref);
    assert(CFEAR_src!=NULL && CFEAR_ref!=NULL);
    CFEAR_Radarodometry::costmetric pnt_cost = CFEAR_Radarodometry::Str2Cost(par.method);

    CFEAR_Radarodometry::n_scan_normal_reg reg(rclcpp::Node::make_shared("alignment_quality"), pnt_cost, CFEAR_Radarodometry::losstype::Huber, 0.3);
    std::vector<CFEAR_Radarodometry::MapNormalPtr> feature_vek = {CFEAR_ref->CFEARFeatures_, CFEAR_src->CFEARFeatures_};
    std::vector<Eigen::Affine3d> Tvek = {CFEAR_ref->GetAffine(),CFEAR_src->GetAffine()*Toffset};
    if(par_.visualize){
        CFEAR_Radarodometry::MapPointNormal::PublishMap("scan1", feature_vek[0], Tvek[0], "world", 1 );
        CFEAR_Radarodometry::MapPointNormal::PublishMap("scan2", feature_vek[1], Tvek[1], "world", -1);
    }
    double score = 0;
    if(reg.GetCost(feature_vek, Tvek, score, residuals_)){
        const double tot_size = static_cast<double>(CFEAR_src->CFEARFeatures_->GetSize() + CFEAR_ref->CFEARFeatures_->GetSize()) / 2.0;
        quality_ = {score, (double)residuals_.size(), tot_size};
        valid_ = true;
    }else{
        quality_ = {0, 0, 0};
        valid_ = true;
    }
}


/////**************** Publishing tools ******************////////
std::map<std::string, rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr> AlignmentQualityPlot::pubs = std::map<std::string, rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr>();

void AlignmentQualityPlot::PublishPoseScan(const std::string& topic, std::shared_ptr<PoseScan>& scan_plot, const Eigen::Affine3d& T, const std::string& frame_id){
    if(scan_plot == NULL)
        return;

    pcl::PointCloud<pcl::PointXYZI>::Ptr cld_plot = scan_plot->GetCloudNoCopy(); //Extract point cloud from PoseScan
    PublishCloud(topic,cld_plot,T,frame_id);
        
    auto cfear = std::dynamic_pointer_cast<CFEARFeatures>(scan_plot);
    if(cfear  != NULL){
        Eigen::Affine3d Tnc = T;
        CFEAR_Radarodometry::MapPointNormal::PublishMap("CFEARFatures",cfear->CFEARFeatures_,Tnc,"world",-1);
    }
}

void AlignmentQualityPlot::PublishCloud(const std::string& topic, pcl::PointCloud<pcl::PointXYZI>::Ptr& cld_plot, const Eigen::Affine3d& T, const std::string& frame_id){

    auto it = AlignmentQualityPlot::pubs.find(topic);
    if(it == pubs.end()){
        auto nh = std::make_shared<rclcpp::Node>("pcl_publisher");
        pubs[topic] = nh->create_publisher<sensor_msgs::msg::PointCloud2>(topic,1000);
    }
    sensor_msgs::msg::PointCloud2 cld_msg;
    pcl::toROSMsg(*cld_plot, cld_msg);
    cld_msg.header.frame_id = frame_id;
    cld_msg.header.stamp = rclcpp::Clock{RCL_ROS_TIME}.now();
    pubs[topic]->publish(std::move(cld_msg));
    PublishTransform(T,frame_id, rclcpp::Clock{RCL_ROS_TIME}.now());
}

void AlignmentQualityPlot::PublishTransform(const Eigen::Affine3d& T, const std::string& frame_id, const rclcpp::Time& t){
    static tf2_ros::TransformBroadcaster Tbr(rclcpp::Node::make_shared("alignment_quality"));
    geometry_msgs::msg::TransformStamped Tf = tf2::eigenToTransform(T);
    Tf.header.stamp = t;
    Tf.header.frame_id = "world";
    Tf.child_frame_id = frame_id;
    Tbr.sendTransform(Tf);
}
}


#include "alignment_checker/ScanType.h"
namespace CorAlignment {

int PoseScan::pose_count = 1;

std::string Scan2str(const scan_type& val){
    switch (val){
    case kstrongStructured: return "kstrongStructured";
    case cfear: return "cfear";
    default: return "none";
    }
}
scan_type Str2Scan(const std::string& val){
    if (val=="kstrongStructured")
        return scan_type::kstrongStructured;
    else if (val=="cfear")
        return scan_type::cfear;
    else
        return scan_type::none;
}
PoseScan::PoseScan(const PoseScan::Parameters pars, const Eigen::Affine3d& T, const Eigen::Affine3d& Tmotion)
    : Test_(T), Tmotion_(Tmotion), pose_id(pose_count++),pars_(pars),cloud_(new pcl::PointCloud<pcl::PointXYZI>())
{

}

// New constructor
PoseScan::PoseScan(const PoseScan::Parameters pars, const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud, const Eigen::Affine3d& T, const Eigen::Affine3d& Tmotion)
    : Test_(T), Tmotion_(Tmotion), pose_id(pose_count++),pars_(pars)
{
    // cloud_(cloud)
}

RawRadar::RawRadar(const PoseScan::Parameters& pars, cv_bridge::CvImagePtr& polar, const Eigen::Affine3d& T, const Eigen::Affine3d& Tmotion)
    : PoseScan(pars,T,Tmotion), range_res_(pars.range_res)
{
    polar_ = polar;
}

// New constructor
RawRadar::RawRadar(const PoseScan::Parameters& pars, const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud, const Eigen::Affine3d& T, const Eigen::Affine3d& Tmotion)
    : PoseScan(pars,cloud,T,Tmotion), range_res_(pars.range_res)
{

}

kstrongStructuredRadar::kstrongStructuredRadar(const PoseScan::Parameters& pars, cv_bridge::CvImagePtr& polar, const Eigen::Affine3d& T, const Eigen::Affine3d& Tmotion, bool peaks)
    : RawRadar(pars, polar, T, Tmotion)
{
    //assert(polar !=NULL);
    CFEAR_Radarodometry::StructuredKStrongest kstrong(polar_->image, pars.z_min, pars.kstrong, pars.sensor_min_distance, pars.range_res);
    kstrong.getPeaksFilteredPointCloud(kstrong_peaks_, peaks); // get peaks
    cloud_ = kstrong_peaks_;

    if(pars.normalize_intensity)
        NormalizeIntensity(cloud_, pars.z_min);

    if(pars.compensate){
        CFEAR_Radarodometry::Compensate(*kstrong_peaks_, Tmotion_, pars.ccw); 
    }
}

// Constructor using point cloud
kstrongStructuredRadar::kstrongStructuredRadar(const PoseScan::Parameters& pars, const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud, const Eigen::Affine3d& T, const Eigen::Affine3d& Tmotion)
    : RawRadar(pars, cloud, T, Tmotion)
{
    polar_ = nullptr;
    
    kstrong_peaks_ = cloud;

    cloud_ = kstrong_peaks_;

    if(pars.normalize_intensity)
        NormalizeIntensity(cloud_, pars.z_min);

    if(pars.compensate){
        CFEAR_Radarodometry::Compensate(*kstrong_peaks_, Tmotion_, pars.ccw);
    }
}

CFEARFeatures::CFEARFeatures(const PoseScan::Parameters& pars, cv_bridge::CvImagePtr& polar, const Eigen::Affine3d& T, const Eigen::Affine3d& Tmotion )
    : RawRadar(pars, polar, T, Tmotion)
{

    CFEARFeatures_ = CFEAR_Radarodometry::MapNormalPtr(new CFEAR_Radarodometry::MapPointNormal(cloud_, pars.resolution));
}

// Contructor without polar image input
CFEARFeatures::CFEARFeatures(const PoseScan::Parameters& pars, const CFEAR_Radarodometry::MapNormalPtr& CFEARFeatures, const Eigen::Affine3d& T, const Eigen::Affine3d& Tmotion )
    : RawRadar(pars, CFEARFeatures->GetScan(), T, Tmotion)
{

    CFEARFeatures_ = CFEARFeatures;
}

pcl::PointCloud<pcl::PointXYZI>::Ptr PoseScan::GetCloudCopy(const Eigen::Affine3d& T){
    pcl::PointCloud<pcl::PointXYZI>::Ptr transformed( new pcl::PointCloud<pcl::PointXYZI>());
    pcl::transformPointCloud(*cloud_, *transformed, T);
    return transformed;
}

PoseScan_S RadarPoseScanFactory(const PoseScan::Parameters& pars, cv_bridge::CvImagePtr radar_msg, const Eigen::Affine3d& T, const Eigen::Affine3d& Tmotion){
    if(pars.scan_type == ScanType::kstrongStructured)
        return PoseScan_S(new kstrongStructuredRadar(pars, radar_msg, T, Tmotion));
    else if(pars.scan_type == cfear)
        return PoseScan_S(new CFEARFeatures(pars, radar_msg, T, Tmotion));

    else return nullptr;
}

}

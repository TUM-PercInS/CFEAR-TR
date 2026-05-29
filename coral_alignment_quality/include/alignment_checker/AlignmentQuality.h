#pragma once


#include "memory.h"
//Eigen
#include "Eigen/Dense"

//PCL
#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
//#include "pcl_ros/point_cloud.h"

#include "pcl/common/transforms.h"
#include "pcl/kdtree/kdtree_flann.h"
#include "pcl/kdtree/kdtree.h"
#include "memory.h"
#include <iomanip>
#include "cfear_radarodometry/n_scan_normal.h"

// ROS tf
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_eigen/tf2_eigen.hpp"
#include "cfear_radarodometry/statistics.h"
//Coral includes
#include "alignment_checker/Utils.h"
#include "alignment_checker/ScanType.h"

namespace CorAlignment{

///////////// BASE /////////////////


class AlignmentQuality
{
public:
    class parameters
    {
    public:
        parameters() {}

        std::string method = "P2L";
        double radius = 3;
        bool weight_res_intensity = false;
        bool output_overlap = true;
        bool visualize = false;

        static const std::vector<std::string> HeaderToString(){
            return { "method" , "radius" , "entropy_setting" };
        }

        const std::vector<std::string> ValsToString() const{
            return { method , std::to_string(radius) };
        }

        const std::string ToString() const {
            std::ostringstream stringStream;
            std::vector<std::string> header = HeaderToString();
            std::vector<std::string> values = ValsToString();
            if(header.size() != values.size())
                throw std::runtime_error("size error ToString");
            for(int i = 0 ; i<header.size() ; i++)
                stringStream << header[i] << "\t" << values[i] <<std::endl;
            return stringStream.str();
        }
    };

    AlignmentQuality(std::shared_ptr<PoseScan> ref, std::shared_ptr<PoseScan> src,  const AlignmentQuality::parameters& par, const Eigen::Affine3d Toffset = Eigen::Affine3d::Identity()) : par_(par), Toffset_(Toffset) {
        src_ = src;
        ref_ = ref;
        quality_ = {0,0,0};
        residuals_ = {0,0,0};
    }

    void Visualize();

    virtual ~AlignmentQuality(){}

    virtual std::vector<double> GetResiduals() {return residuals_;}

    virtual std::vector<double> GetQualityMeasure(){return quality_;}

    std::shared_ptr<PoseScan> src_, ref_;
    AlignmentQuality::parameters par_;
    const Eigen::Affine3d Toffset_;
    std::vector<double> quality_;
    std::vector<double> residuals_;
    bool valid_ = false;
};
typedef std::shared_ptr<AlignmentQuality> AlignmentQuality_S;

/************** P2P ********************/

class p2pQuality: public AlignmentQuality
{
public:

    p2pQuality(std::shared_ptr<PoseScan> ref, std::shared_ptr<PoseScan> src,  const AlignmentQuality::parameters& par, const Eigen::Affine3d Toffset = Eigen::Affine3d::Identity());

    ~p2pQuality(){}

    std::vector<double> GetResiduals() {
        return residuals_;
    }

    std::vector<double> GetQualityMeasure();

protected:
    pcl::KdTreeFLANN<pcl::PointXYZI> kdtree_;
};

class keypointRepetability: public AlignmentQuality
{
public:

    keypointRepetability(std::shared_ptr<PoseScan> ref, std::shared_ptr<PoseScan> src,  const AlignmentQuality::parameters& par, const Eigen::Affine3d Toffset = Eigen::Affine3d::Identity());

    ~keypointRepetability(){}

protected:
    pcl::KdTreeFLANN<pcl::PointXYZI> kdtree_src_, kdtree_ref_;
};

/************** P2D ********************/

class p2dQuality: public AlignmentQuality
{
public:

    p2dQuality(std::shared_ptr<PoseScan> ref, std::shared_ptr<PoseScan> src,  const AlignmentQuality::parameters& par, const Eigen::Affine3d Toffset = Eigen::Affine3d::Identity()) : AlignmentQuality(src, ref, par, Toffset){std::cout<<"p2d quality"<<std::endl;}

    ~p2dQuality(){}

    std::vector<double> GetResiduals(){return {0,0,0}; }
};
/************** P2D ********************/



/************** CorAl *******************/

class CorAl: public AlignmentQuality
{
public:

    CorAl(std::shared_ptr<PoseScan> ref, std::shared_ptr<PoseScan> src,  const AlignmentQuality::parameters& par, const Eigen::Affine3d Toffset = Eigen::Affine3d::Identity())  : AlignmentQuality(src, ref, par, Toffset){}

    ~CorAl(){}

    std::vector<double> GetResiduals(){ return {0,0,0}; }
};

class CFEARQuality: public AlignmentQuality
{
public:

    CFEARQuality(std::shared_ptr<PoseScan> ref, std::shared_ptr<PoseScan> src,  const AlignmentQuality::parameters& par, const Eigen::Affine3d Toffset = Eigen::Affine3d::Identity());

    ~CFEARQuality(){}
};

class CorAlRadarQuality: public AlignmentQuality
{
public:

    CorAlRadarQuality(std::shared_ptr<PoseScan> ref, std::shared_ptr<PoseScan> src,  const AlignmentQuality::parameters& par, const Eigen::Affine3d Toffset = Eigen::Affine3d::Identity());

    ~CorAlRadarQuality(){}

protected:

    void GetNearby(const pcl::PointXY& query, Eigen::MatrixXd& nearby_src, Eigen::MatrixXd& nearby_ref, Eigen::MatrixXd& merged);

    bool Covariance(Eigen::MatrixXd& x, Eigen::Matrix2d& cov, Eigen::Vector2d& mean);

    bool ComputeEntropy(const Eigen::Matrix2d& cov_sep, const Eigen::Matrix2d& cov_joint, int index);

    pcl::PointCloud<pcl::PointXY>::Ptr ref_pcd, src_pcd;

    pcl::KdTreeFLANN<pcl::PointXY> kd_src, kd_ref;

    std::vector<Eigen::Matrix2d> covs_sep_, cov_joint_;
    std::vector<Eigen::Vector2d> means_sep_, means_joint_;

    std::vector<double> sep_res_; // length ref + src
    std::vector<double> sep_intensity_;
    std::vector<bool> sep_valid; // length  ref + src
    std::vector<double> joint_res_; // length ref + src
    std::vector<double> diff_res_; // length ref + src
    double sep_ = 0, joint_ = 0, diff_ = 0, w_sum_ = 0;
    int count_valid = 0;
    double overlap_ = 0;

    pcl::PointCloud<pcl::PointXYZI>::Ptr ref_pcd_entropy, src_pcd_entropy, merged_entropy;

    int overlap_req_ = 1;
};

class AlignmentQualityFactory
{
public:
    static AlignmentQuality_S CreateQualityType(std::shared_ptr<PoseScan>& ref, std::shared_ptr<PoseScan>& src,  const AlignmentQuality::parameters& pars, const Eigen::Affine3d& Toffset = Eigen::Affine3d::Identity()) {
        AlignmentQuality_S quality = nullptr;

        // CFEAR FEATURES + ANY SCORE (P2P/P2L/P2D)
        if(std::dynamic_pointer_cast<CFEARFeatures>(ref)!=nullptr && std::dynamic_pointer_cast<CFEARFeatures>(src)!=nullptr){
            quality = std::make_shared<CFEARQuality>(CFEARQuality(ref,src,pars,Toffset));
        }
        else if(std::dynamic_pointer_cast<kstrongStructuredRadar>(ref)!=nullptr && std::dynamic_pointer_cast<kstrongStructuredRadar>(src)!=nullptr){
            if(pars.method=="Coral")
                quality = std::make_shared<CorAlRadarQuality>(CorAlRadarQuality(ref,src,pars,Toffset));
            else if(pars.method=="P2P")
                quality = AlignmentQuality_S(new p2pQuality(ref,src,pars,Toffset));
        }
        if(quality == nullptr){
            std::cerr<<"no quality metric for scan typee"<<std::endl;
            exit(0);
        }
        return quality;
    }
};

class AlignmentQualityPlot
{
public:
    AlignmentQualityPlot() {}

    static void PublishPoseScan(const std::string& topic, std::shared_ptr<PoseScan>& scan_plot, const Eigen::Affine3d& T, const std::string& frame_id);

    static void PublishCloud(const std::string& topic, pcl::PointCloud<pcl::PointXYZI>::Ptr& cld_plot, const Eigen::Affine3d& T, const std::string& frame_id);

    static void PublishTransform(const Eigen::Affine3d& T, const std::string& frame_id, const rclcpp::Time& t);

    static std::map<std::string, rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr> pubs;


};

}

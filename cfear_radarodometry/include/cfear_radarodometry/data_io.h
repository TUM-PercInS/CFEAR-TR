#include <time.h>
#include <fstream>
#include <cstdio>

#include "cfear_radarodometry/types.h"
#include "boost/program_options.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

#include "cfear_radarodometry/radar_driver.h"
#include "cfear_radarodometry/odometrykeyframefuser.h"
#include "cfear_radarodometry/eval_trajectory.h"

#include <rosbag2_cpp/readers/sequential_reader.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/serialized_bag_message.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>

#include <pcl/kdtree/kdtree_flann.h>

#include <filesystem>

#include <opencv2/opencv.hpp>

namespace CFEAR_Radarodometry {

class DataReader {
public:
  DataReader() = default;
  virtual ~DataReader() = default;
  virtual bool getNextImageAndPose(size_t& stamp, cv::Mat& image, std::shared_ptr<Eigen::Affine3d>& pose) = 0;
  virtual size_t getTotalFrames() const = 0;
};

class ImageReader : public DataReader {
public:
  ImageReader(const std::string& sequence_path);
  ~ImageReader() override = default;

  bool getNextImageAndPose(size_t& stamp, cv::Mat& image, std::shared_ptr<Eigen::Affine3d>& pose) override;
  size_t getTotalFrames() const override;

protected:
  virtual void loadGtPoses(const std::string& csv_file_path) = 0;
  std::string sequence_path_;
  std::vector<size_t> stamps_;
  std::vector<Eigen::Affine3d> gt_poses_;
  size_t current_index_ = 0;
};

class BoreasImageReader : public ImageReader {
public:
  BoreasImageReader(const std::string& sequence_path);
private:
  void loadGtPoses(const std::string& csv_file_path) override;
};

class OxfordImageReader : public ImageReader {
public:
  OxfordImageReader(const std::string& sequence_path);
private:
  void loadGtPoses(const std::string& csv_file_path) override;
};

class HerculesImageReader : public DataReader {
public:
  HerculesImageReader(const std::string& sequence_path);
  ~HerculesImageReader() override = default;
  bool getNextImageAndPose(size_t& stamp, cv::Mat& image, std::shared_ptr<Eigen::Affine3d>& pose) override;
  size_t getTotalFrames() const override;
private:
  void loadGtPoses(const std::string& csv_file_path);
  std::string sequence_path_;
  std::vector<size_t> stamps_;
  std::vector<Eigen::Affine3d> gt_poses_;
  size_t current_index_ = 0;
};

class Rosbag2WGtReader : public DataReader {
public:
  explicit Rosbag2WGtReader(const std::string& bag_path);
  ~Rosbag2WGtReader() override = default;
  bool getNextImageAndPose(size_t& stamp, cv::Mat& image, std::shared_ptr<Eigen::Affine3d>& pose) override;
  size_t getTotalFrames() const override;
private:
  template<typename T>
  void deserialize(const std::shared_ptr<rosbag2_storage::SerializedBagMessage> & msg,
                    T & out_msg)
  {
    rclcpp::SerializedMessage serialized_msg(*msg->serialized_data);
    rclcpp::Serialization<T> serializer;
    serializer.deserialize_message(&serialized_msg, &out_msg);
  }
  std::string bag_path_;
  std::shared_ptr<rosbag2_cpp::Reader> reader_;
  std::vector<std::shared_ptr<rosbag2_storage::SerializedBagMessage>> image_msgs_;
  std::vector<std::shared_ptr<rosbag2_storage::SerializedBagMessage>> pose_msgs_;
  size_t idx_ = 0;
}; 

} // namespace CFEAR_Radarodometry
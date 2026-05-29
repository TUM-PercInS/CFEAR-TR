#include "cfear_radarodometry/data_io.h"

namespace CFEAR_Radarodometry {

ImageReader::ImageReader(const std::string& sequence_path)
: sequence_path_(sequence_path) {
  for (const auto & entry : std::filesystem::directory_iterator(sequence_path_ + "/radar/")) {
    if (entry.path().extension() == ".png") {
      std::string stem = entry.path().stem().string();
      stamps_.push_back(static_cast<size_t>(std::stoull(stem) * 1000)); // Convert microseconds to nanoseconds
    }
  }
  std::sort(stamps_.begin(), stamps_.end());
}

bool ImageReader::getNextImageAndPose(size_t& stamp, cv::Mat& image, std::shared_ptr<Eigen::Affine3d>& pose) {
  if (current_index_ >= stamps_.size() || current_index_ >= gt_poses_.size()) {
    return false;
  }
  stamp = stamps_[current_index_];
  pose = std::make_shared<Eigen::Affine3d>(gt_poses_[current_index_]);
  std::string image_path = sequence_path_ + "/radar/" + std::to_string(stamp/1000) + ".png";
  image = cv::imread(image_path, cv::IMREAD_GRAYSCALE);
  if (image.empty()) {
    std::cerr << "Failed to load image: " << image_path << std::endl;
    return false;
  }
  current_index_++;
  return true;
}

size_t ImageReader::getTotalFrames() const {
  return stamps_.size();
}

BoreasImageReader::BoreasImageReader(const std::string& sequence_path):
ImageReader(sequence_path) {
  loadGtPoses(sequence_path_ + "/applanix/radar_poses.csv");
  std::cout << "Loaded " << stamps_.size() << " radar images and " << gt_poses_.size() << " ground truth poses." << std::endl;
}

void BoreasImageReader::loadGtPoses(const std::string& csv_file_path) {
  Eigen::Affine3d pose = Eigen::Affine3d::Identity();
  std::ifstream csv_file(csv_file_path);
  if (!csv_file.is_open()) {
    std::cerr << "Failed to open " << csv_file_path << std::endl;
    return;
  }
  std::string line;
  std::getline(csv_file, line); // Skip header
  while (std::getline(csv_file, line)) {
    std::istringstream ss(line);
    std::vector<std::string> tokens;
    std::string token;
      while (std::getline(ss, token, ',')) {
      tokens.push_back(token);
    }
    if (tokens.size() < 10) {
      std::cerr << "CSV row does not have enough columns." << std::endl;
      return;
    }
    double easting = std::stod(tokens[1]);
    double northing = std::stod(tokens[2]);
    double altitude = std::stod(tokens[3]);
    double heading = std::stod(tokens[9]);

    pose.translation() = Eigen::Vector3d(easting, northing, altitude);
    Eigen::AngleAxisd rot_z(heading, Eigen::Vector3d::UnitZ());
    pose.linear() = rot_z.toRotationMatrix();
    gt_poses_.push_back(pose);
    if (gt_poses_.size() >= stamps_.size()) {
      std::cout << "All ground truth poses loaded." << std::endl;
      break;
    }
  }
}

OxfordImageReader::OxfordImageReader(const std::string& sequence_path):
ImageReader(sequence_path) {
  loadGtPoses(sequence_path_ + "/gt/radar_odometry.csv");
  std::cout << "Loaded " << stamps_.size() << " radar images and " << gt_poses_.size() << " ground truth poses." << std::endl;
}

void OxfordImageReader::loadGtPoses(const std::string& csv_file_path) {
  Eigen::Affine3d pose = Eigen::Affine3d::Identity();
  std::ifstream csv_file(csv_file_path);
  if (!csv_file.is_open()) {
    std::cerr << "Failed to open " << csv_file_path << std::endl;
    return;
  }
  Eigen::Affine3d current_pose = Eigen::Affine3d::Identity();
  gt_poses_.push_back(current_pose); // First pose is identity // ? correct?
  std::string line;
  std::getline(csv_file, line); // Skip header
  while (std::getline(csv_file, line)) {
    std::istringstream ss(line);
    std::vector<std::string> tokens;
    std::string token;
      while (std::getline(ss, token, ',')) {
      tokens.push_back(token);
    }
    if (tokens.size() < 10) {
      std::cerr << "CSV row does not have enough columns." << std::endl;
      return;
    }
    double x = std::stod(tokens[2]);
    double y = std::stod(tokens[3]);
    double z = std::stod(tokens[4]);
    double yaw = std::stod(tokens[7]);

    pose.translation() = Eigen::Vector3d(x, y, z);
    Eigen::AngleAxisd rot_z(yaw, Eigen::Vector3d::UnitZ());
    pose.linear() = rot_z.toRotationMatrix();
    current_pose = current_pose * pose;
    gt_poses_.push_back(current_pose);
    if (gt_poses_.size() >= stamps_.size()) {
      std::cout << "All ground truth poses loaded." << std::endl;
      break;
    }
  }
}

HerculesImageReader::HerculesImageReader(const std::string& sequence_path):
sequence_path_(sequence_path) {

  for (const auto & entry : std::filesystem::directory_iterator(sequence_path_ + "/Navtech/polar/")) {
    if (entry.path().extension() == ".png") {
      std::string stem = entry.path().stem().string();
      stamps_.push_back(static_cast<size_t>(std::stoull(stem))); 
    }
  }
  std::sort(stamps_.begin(), stamps_.end());
  loadGtPoses(sequence_path_ + "/Navtech_gt.txt");
  std::cout << "Loaded " << stamps_.size() << " radar images and " << gt_poses_.size() << " ground truth poses." << std::endl;
}

bool HerculesImageReader::getNextImageAndPose(size_t& stamp, cv::Mat& image, std::shared_ptr<Eigen::Affine3d>& pose) {
  if (current_index_ >= stamps_.size() || current_index_ >= gt_poses_.size()) {
    return false;
  }
  stamp = stamps_[current_index_];
  pose = std::make_shared<Eigen::Affine3d>(gt_poses_[current_index_]);
  std::string image_path = sequence_path_ + "/Navtech/polar/" + std::to_string(stamp) + ".png";
  image = cv::imread(image_path, cv::IMREAD_GRAYSCALE);
  if (image.empty()) {
    std::cerr << "Failed to load image: " << image_path << std::endl;
    return false;
  }
  current_index_++;
  return true;
}

void HerculesImageReader::loadGtPoses(const std::string& csv_file_path) {
  Eigen::Affine3d pose = Eigen::Affine3d::Identity();
  std::ifstream csv_file(csv_file_path);
  if (!csv_file.is_open()) {
    std::cerr << "Failed to open " << csv_file_path << std::endl;
    return;
  }
  std::string line;
  while (std::getline(csv_file, line)) {
    std::istringstream ss(line);
    std::vector<std::string> tokens;
    std::string token;
      while (std::getline(ss, token, ' ')) {
      tokens.push_back(token);
    }
    if (tokens.size() < 8) {
      std::cerr << "CSV row does not have enough columns." << std::endl;
      return;
    }
    double x = std::stod(tokens[1]);
    double y = std::stod(tokens[2]);
    double z = std::stod(tokens[3]);
    double qx = std::stod(tokens[4]);
    double qy = std::stod(tokens[5]);
    double qz = std::stod(tokens[6]);
    double qw = std::stod(tokens[7]);

    pose.translation() = Eigen::Vector3d(x, y, z);
    Eigen::Quaterniond q(qw, qx, qy, qz);
    pose.linear() = q.toRotationMatrix();
    pose.linear() = pose.linear() * Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX());
    pose.linear()(0,2) = 0; pose.linear()(2,0) = 0; pose.linear()(2,1) = 0; pose.linear()(1,2) = 0; pose.linear()(2,2) = 1; pose.translation()(2) = 0; // 3d -> 2d
    gt_poses_.push_back(pose);
    if (gt_poses_.size() >= stamps_.size()) {
      std::cout << "All ground truth poses loaded." << std::endl;
      break;
    }
  }
}

size_t HerculesImageReader::getTotalFrames() const {
  return stamps_.size();
}

Rosbag2WGtReader::Rosbag2WGtReader(const std::string & bag_path) : bag_path_(bag_path) {
  using rosbag2_cpp::Reader;
  reader_ = std::make_shared<Reader>();

  reader_->open(bag_path_);

  // Preload all message pointers (mimics rosbag::View)
  while (reader_->has_next()) {
    auto msg = reader_->read_next();  // SerializedBagMessage

    const std::string & topic = msg->topic_name;

    if (topic == "/Navtech/Polar") {
      image_msgs_.push_back(msg);
    } else if (topic == "/gt") {
      pose_msgs_.push_back(msg);
    }
  }
}

bool Rosbag2WGtReader::getNextImageAndPose(size_t& stamp, cv::Mat& image, std::shared_ptr<Eigen::Affine3d>& pose) {
  if (idx_ >= image_msgs_.size()) {
    return false;
  }

  // Deserialize image
  sensor_msgs::msg::Image img_msg;
  deserialize(image_msgs_[idx_], img_msg);

  stamp = img_msg.header.stamp.nanosec;

  cv::Mat img_cv(img_msg.height, img_msg.width,
                  CV_8UC1,
                  const_cast<uint8_t*>(img_msg.data.data()),
                  img_msg.step);

  image = img_cv.clone();

  if (pose_msgs_.size() == 0) {
    idx_++;
    return true;  //early return as no poses are available
  }
  // Deserialize pose
  nav_msgs::msg::Odometry pose_msg;
  deserialize(pose_msgs_[idx_], pose_msg);

  Eigen::Quaterniond q(
    pose_msg.pose.pose.orientation.w,
    pose_msg.pose.pose.orientation.x,
    pose_msg.pose.pose.orientation.y,
    pose_msg.pose.pose.orientation.z);

  Eigen::Vector3d t(
    pose_msg.pose.pose.position.x,
    pose_msg.pose.pose.position.y,
    pose_msg.pose.pose.position.z);

  pose = std::make_shared<Eigen::Affine3d>();
  pose->translation() = t;
  pose->linear() = q.toRotationMatrix();

  if (bag_path_.find("boreas") != std::string::npos) {
    pose->linear() = pose->linear() * Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX());
  }

  // Project to 2D
  pose->linear()(0,2) = 0;
  pose->linear()(2,0) = 0;
  pose->linear()(2,1) = 0;
  pose->linear()(1,2) = 0;
  pose->linear()(2,2) = 1;
  pose->translation()(2) = 0;
  
  idx_++;
  return true;
}

size_t Rosbag2WGtReader::getTotalFrames() const { return image_msgs_.size(); }

} // namespace CFEAR_Radarodometry
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>
#include <rclcpp/rclcpp.hpp>
#include <unistd.h>

#include "common/ros/PointCloudOps.h"
#include "lesta/ros/config.h"

namespace {

namespace fs = std::filesystem;
using Cloud = pcl::PointCloud<Laser>;

struct Pose {
  Eigen::Vector3d position;
  Eigen::Quaterniond orientation;
};

std::vector<Pose> loadPoses(const fs::path &path) {
  std::ifstream file(path);
  if (!file) {
    throw std::runtime_error("Cannot open pose file: " + path.string());
  }

  std::vector<Pose> poses;
  std::string line;
  std::size_t line_number = 0;
  while (std::getline(file, line)) {
    ++line_number;
    const auto first = line.find_first_not_of(" \t\r");
    if (first == std::string::npos || line[first] == '#') {
      continue;
    }

    std::istringstream row(line);
    Pose pose;
    double timestamp, qx, qy, qz, qw;
    if (!(row >> timestamp >> pose.position.x() >> pose.position.y() >>
          pose.position.z() >> qx >> qy >> qz >> qw) ||
        !std::isfinite(timestamp) || !pose.position.allFinite()) {
      throw std::runtime_error("Invalid pose in " + path.string() + ":" +
                               std::to_string(line_number));
    }

    pose.orientation = Eigen::Quaterniond(qw, qx, qy, qz);
    const double norm = pose.orientation.norm();
    if (!std::isfinite(norm) || norm == 0.0) {
      throw std::runtime_error("Invalid quaternion in " + path.string() + ":" +
                               std::to_string(line_number));
    }
    pose.orientation.coeffs() /= norm;
    poses.push_back(pose);
  }

  if (!file.eof()) {
    throw std::runtime_error("Error reading pose file: " + path.string());
  }
  if (poses.empty()) {
    throw std::runtime_error("No poses in " + path.string());
  }
  return poses;
}

void saveMap(const fs::path &path, const Cloud &cloud) {
  // Write beside the destination so a failed save leaves any previous map intact.
  auto temporary_path = path.string() + ".XXXXXX";
  const int descriptor = mkstemp(temporary_path.data());
  if (descriptor == -1) {
    throw std::runtime_error("Cannot create temporary map file beside " + path.string());
  }
  close(descriptor);
  try {
    if (pcl::io::savePCDFileBinary(temporary_path, cloud) != 0) {
      throw std::runtime_error("Cannot write map: " + path.string());
    }
    fs::rename(temporary_path, path);
  } catch (...) {
    std::error_code ignored;
    fs::remove(temporary_path, ignored);
    throw;
  }
}

void runOfflineMapping(rclcpp::Node &node) {
  const auto pcd_dir = fs::path(lesta_ros::expandUserPath(
      node.declare_parameter<std::string>("pcd_dir", "")));
  const auto pose_param = lesta_ros::expandUserPath(
      node.declare_parameter<std::string>("pose_file", ""));
  const auto pose_file = pose_param.empty() ? pcd_dir / "alidarstate.txt" : fs::path(pose_param);
  const auto output_pcd = fs::path(lesta_ros::expandUserPath(
      node.declare_parameter<std::string>("output_pcd", "trav_map.pcd")));
  const auto model_path = lesta_ros::expandUserPath(
      node.declare_parameter<std::string>("model_path", ""));

  lesta::HeightMapper::Config mapper_config;
  mapper_config.estimator_type = "StatMean";
  mapper_config.frame_id = "map";
  mapper_config.map_length_x = node.declare_parameter<double>("map_length_x", 70.0);
  mapper_config.map_length_y = node.declare_parameter<double>("map_length_y", 70.0);
  mapper_config.grid_resolution = node.declare_parameter<double>("grid_resolution", 0.1);
  mapper_config.min_height = node.declare_parameter<double>("min_height_threshold", -4.0);
  mapper_config.max_height = node.declare_parameter<double>("max_height_threshold", -0.5);

  const double scan_range = node.declare_parameter<double>("scan_filter_range", 15.0);
  const double range_x = node.declare_parameter<double>("scan_filter_range_x", scan_range);
  const double range_y = node.declare_parameter<double>("scan_filter_range_y", scan_range);
  const double min_x = node.declare_parameter<double>("min_x_threshold", 0.0);
  const double pca_radius = node.declare_parameter<double>("pca_radius", 0.3);
  const double binary_threshold = node.declare_parameter<double>("binary_threshold", 0.5);
  auto output_mode = node.declare_parameter<std::string>("output_mode", "probability");
  std::transform(output_mode.begin(), output_mode.end(), output_mode.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

  if (!fs::is_directory(pcd_dir)) {
    throw std::runtime_error("pcd_dir must be a directory containing numbered PCD files");
  }
  if (!fs::is_regular_file(model_path)) {
    throw std::runtime_error("model_path must point to a TorchScript model: " + model_path);
  }
  if (output_pcd.filename().empty() || fs::is_directory(output_pcd) ||
      (output_pcd.has_parent_path() && !fs::is_directory(output_pcd.parent_path()))) {
    throw std::runtime_error("output_pcd must be a file in an existing directory");
  }
  if (output_mode != "probability" && output_mode != "binary" &&
      output_mode != "binarized") {
    throw std::runtime_error("output_mode must be probability, binary or binarized");
  }
  if (!std::isfinite(mapper_config.grid_resolution) || mapper_config.grid_resolution <= 0.0 ||
      !std::isfinite(mapper_config.map_length_x) ||
      mapper_config.map_length_x < mapper_config.grid_resolution ||
      !std::isfinite(mapper_config.map_length_y) ||
      mapper_config.map_length_y < mapper_config.grid_resolution ||
      !std::isfinite(pca_radius) || pca_radius <= 0.0) {
    throw std::runtime_error("Invalid map size, grid resolution or PCA radius");
  }
  const double x_min = std::max(min_x, 1e-6);
  const double x_max = std::min(range_x, mapper_config.map_length_x / 2.0);
  const double half_y = std::min(range_y, mapper_config.map_length_y / 2.0);
  if (!std::isfinite(min_x) || !std::isfinite(range_x) || !std::isfinite(range_y) ||
      x_min >= x_max || half_y <= 0.0 ||
      !std::isfinite(mapper_config.min_height) || !std::isfinite(mapper_config.max_height) ||
      mapper_config.min_height > mapper_config.max_height) {
    throw std::runtime_error("Invalid scan filter bounds");
  }
  if (!std::isfinite(binary_threshold) || binary_threshold < 0.0 || binary_threshold > 1.0) {
    throw std::runtime_error("binary_threshold must be between 0 and 1");
  }

  const auto poses = loadPoses(pose_file);
  const auto logger = node.get_logger();
  RCLCPP_INFO(logger, "Loaded %zu poses from %s", poses.size(), pose_file.c_str());

  lesta::HeightMapper mapper(mapper_config);
  lesta::FeatureExtractor feature_extractor({pca_radius});
  lesta::TraversabilityEstimator estimator(
      {model_path, 4, static_cast<float>(binary_threshold),
       {"step", "slope", "roughness", "curvature"}});
  const auto &output_layer = output_mode == "probability"
      ? lesta::layers::Traversability::PROBABILITY : lesta::layers::Traversability::BINARY;

  Cloud stitched;
  stitched.header.frame_id = mapper_config.frame_id;
  const auto scan = pcl::make_shared<Cloud>();
  auto height_filtered = pcl::make_shared<Cloud>();
  const auto scan_in_map = pcl::make_shared<Cloud>();
  auto &map = mapper.getHeightMap();
  std::size_t skipped = 0;

  for (std::size_t i = 0; i < poses.size() && rclcpp::ok(); ++i) {
    if (i % 50 == 0 || i + 1 == poses.size()) {
      RCLCPP_INFO(logger, "Processing frame %zu/%zu", i + 1, poses.size());
    }
    const auto scan_path = pcd_dir / (std::to_string(i) + ".pcd");
    if (!fs::is_regular_file(scan_path) || pcl::io::loadPCDFile(scan_path.string(), *scan) < 0) {
      RCLCPP_WARN(logger, "Skipping unreadable PCD: %s", scan_path.c_str());
      ++skipped;
      continue;
    }

    mapper.fastHeightFilter<Laser>(scan, height_filtered);
    auto filtered = PointCloudOps::passThrough<Laser>(height_filtered, "x", x_min, x_max);
    filtered = PointCloudOps::passThrough<Laser>(filtered, "y", -half_y, half_y);
    if (filtered->empty()) {
      continue;
    }

    // Each keyframe has its own local elevation map in the global frame.
    const auto &pose = poses[i];
    mapper.moveMapOrigin(pose.position.head<2>());
    mapper.clearMap();
    const Eigen::Affine3d transform = Eigen::Translation3d(pose.position) * pose.orientation;
    pcl::transformPointCloud(*filtered, *scan_in_map, transform);
    scan_in_map->header.frame_id = map.getFrameId();
    const auto rasterized = mapper.heightMapping<Laser>(scan_in_map);
    if (!rasterized || rasterized->empty()) {
      continue;
    }
    mapper.raycasting<Laser>(pose.position.cast<float>(), rasterized);

    std::vector<grid_map::Index> indices;
    indices.reserve(rasterized->size());
    for (const auto &point : *rasterized) {
      grid_map::Index index;
      if (map.getIndex(grid_map::Position(point.x, point.y), index)) {
        indices.push_back(index);
      }
    }
    feature_extractor.extractFeatures(map, indices);
    estimator.estimateTraversability(map, indices);

    for (const auto &index : indices) {
      grid_map::Position3 position;
      if (!map.getPosition3(height_mapping::layers::Height::ELEVATION, index, position)) {
        continue;
      }
      const float intensity = map.at(output_layer, index);
      if (std::isfinite(intensity)) {
        stitched.push_back(Laser(position.x(), position.y(), position.z(), intensity));
      }
    }
  }

  if (stitched.empty()) {
    throw std::runtime_error("No traversability points generated. Check input scans and filter bounds.");
  }
  if (!rclcpp::ok()) {
    RCLCPP_WARN(logger, "Interrupted. Saving the map accumulated so far.");
  }
  saveMap(output_pcd, stitched);
  RCLCPP_INFO(logger, "Saved %zu points to %s (%zu unreadable PCD files skipped)",
              stitched.size(), output_pcd.c_str(), skipped);
}

}  // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  const auto node = std::make_shared<rclcpp::Node>("offline_trav_mapping_node");
  int status = 0;
  try {
    runOfflineMapping(*node);
  } catch (const std::exception &error) {
    RCLCPP_ERROR(node->get_logger(), "%s", error.what());
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}

#pragma once

#include <cstdlib>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "lesta/core/core.h"

namespace lesta_ros {

/**
 * @brief Expand a leading "~", "$HOME" or "${HOME}" in a path with the home directory.
 *        (ROS 2 parameter files do not support launch-style substitutions.)
 */
inline std::string expandUserPath(const std::string &path) {
  const char *home = std::getenv("HOME");
  if (!home || path.empty())
    return path;

  const std::string home_str(home);
  if (path == "~")
    return home_str;
  if (path.rfind("~/", 0) == 0)
    return home_str + path.substr(1);
  if (path.rfind("$HOME", 0) == 0)
    return home_str + path.substr(5);
  if (path.rfind("${HOME}", 0) == 0)
    return home_str + path.substr(7);
  return path;
}

} // namespace lesta_ros

namespace lesta_ros::height_mapper {

inline lesta::HeightMapper::Config loadConfig(rclcpp::Node &node) {

  lesta::HeightMapper::Config cfg;
  cfg.estimator_type =
      node.declare_parameter<std::string>("height_mapper.estimator_type", "StatMean");
  cfg.frame_id = node.declare_parameter<std::string>("height_mapper.frame_id", "map");
  cfg.map_length_x = node.declare_parameter<double>("height_mapper.map_length_x", 10.0);
  cfg.map_length_y = node.declare_parameter<double>("height_mapper.map_length_y", 10.0);
  cfg.grid_resolution =
      node.declare_parameter<double>("height_mapper.grid_resolution", 0.1);
  cfg.min_height =
      node.declare_parameter<double>("height_mapper.min_height_threshold", -0.2);
  cfg.max_height =
      node.declare_parameter<double>("height_mapper.max_height_threshold", 1.5);
  return cfg;
}
} // namespace lesta_ros::height_mapper

namespace lesta_ros::global_mapper {

inline lesta::GlobalMapper::Config loadConfig(rclcpp::Node &node) {

  lesta::GlobalMapper::Config cfg;
  cfg.estimator_type =
      node.declare_parameter<std::string>("height_mapper.estimator_type", "StatMean");
  cfg.frame_id = node.declare_parameter<std::string>("height_mapper.frame_id", "map");
  cfg.map_length_x = node.declare_parameter<double>("height_mapper.map_length_x", 400.0);
  cfg.map_length_y = node.declare_parameter<double>("height_mapper.map_length_y", 400.0);
  cfg.grid_resolution =
      node.declare_parameter<double>("height_mapper.grid_resolution", 0.1);
  cfg.min_height =
      node.declare_parameter<double>("height_mapper.min_height_threshold", -0.2);
  cfg.max_height =
      node.declare_parameter<double>("height_mapper.max_height_threshold", 1.5);

  const char *home = std::getenv("HOME");
  const std::string default_save_dir =
      home ? std::string(home) + "/Downloads" : std::string("/tmp");
  cfg.map_save_dir = expandUserPath(node.declare_parameter<std::string>(
      "height_mapper.map_save_dir", default_save_dir));
  return cfg;
}
} // namespace lesta_ros::global_mapper

namespace lesta_ros::feature_extractor {

inline lesta::FeatureExtractor::Config loadConfig(rclcpp::Node &node) {

  lesta::FeatureExtractor::Config cfg;
  cfg.pca_radius = node.declare_parameter<double>("feature_extractor.pca_radius", 0.2);

  return cfg;
}
} // namespace lesta_ros::feature_extractor

namespace lesta_ros::label_generator {

inline lesta::LabelGenerator::Config loadConfig(rclcpp::Node &node) {

  lesta::LabelGenerator::Config cfg;
  cfg.footprint_radius =
      node.declare_parameter<double>("label_generator.footprint_radius", 0.5);
  cfg.max_traversable_step =
      node.declare_parameter<double>("label_generator.max_traversable_step", 0.1);

  return cfg;
}
} // namespace lesta_ros::label_generator

namespace lesta_ros::traversability_estimator {

inline lesta::TraversabilityEstimator::Config loadConfig(rclcpp::Node &node) {

  lesta::TraversabilityEstimator::Config cfg;

  cfg.model_path = expandUserPath(
      node.declare_parameter<std::string>("traversability_network.model_path", ""));
  cfg.input_dimension =
      node.declare_parameter<int>("traversability_network.input_dimension", 4);
  cfg.feature_fields = node.declare_parameter<std::vector<std::string>>(
      "traversability_network.feature_fields",
      {"step", "slope", "roughness", "curvature", "elevation_variance"});
  cfg.binary_threshold = static_cast<float>(
      node.declare_parameter<double>("traversability_network.binary_threshold", 0.5));
  return cfg;
}
} // namespace lesta_ros::traversability_estimator

namespace lesta_ros::traversability_mapper {

inline lesta::TraversabilityMapper::Config loadConfig(rclcpp::Node &node) {

  lesta::TraversabilityMapper::Config cfg;
  cfg.model_path = expandUserPath(
      node.declare_parameter<std::string>("traversability_mapper.model_path", ""));
  cfg.feature_fields = node.declare_parameter<std::vector<std::string>>(
      "traversability_mapper.feature_fields",
      {"step", "slope", "roughness", "curvature"});
  cfg.input_dimension =
      node.declare_parameter<int>("traversability_mapper.input_dimension", 4);
  cfg.binary_threshold = static_cast<float>(
      node.declare_parameter<double>("traversability_mapper.binary_threshold", 0.5));

  // mapping parameters
  cfg.use_log_odds_update = node.declare_parameter<bool>(
      "traversability_mapper.use_log_odds_update", true);
  cfg.learning_rate = static_cast<float>(
      node.declare_parameter<double>("traversability_mapper.learning_rate", 0.7));
  cfg.prob_min = static_cast<float>(
      node.declare_parameter<double>("traversability_mapper.prob_min", 0.01));
  cfg.prob_max = static_cast<float>(
      node.declare_parameter<double>("traversability_mapper.prob_max", 0.99));
  return cfg;
}
} // namespace lesta_ros::traversability_mapper

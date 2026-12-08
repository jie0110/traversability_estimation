#include "lesta/ros/trav_prediction_node.h"

#include <chrono>
#include <string>
#include <utility>
#include <vector>

#include <grid_map_ros/GridMapRosConverter.hpp>
#include <pcl_conversions/pcl_conversions.h>

#include "lesta/ros/config.h"

namespace lesta_ros {

TravPredictionNode::TravPredictionNode()
    : rclcpp::Node("trav_prediction_node"), tf_(this) {

  // Configs from trav_prediction_node.yaml, feature_extraction_params.yaml
  TravPredictionNode::loadConfig();
  initializePubSubs();
  initializeTimers();

  frame_id_ = FrameID::loadFromConfig(*this);

  // Height Mapper
  mapper_ = std::make_unique<lesta::HeightMapper>(height_mapper::loadConfig(*this));

  // Feature Extractor
  feature_extractor_ = std::make_unique<lesta::FeatureExtractor>(
      feature_extractor::loadConfig(*this));

  // Traversability Network
  trav_estimator_ = std::make_unique<lesta::TraversabilityEstimator>(
      traversability_estimator::loadConfig(*this));

  std::cout << "\033[1;33m[lesta_ros::TravPredictionNode]: "
               "Traversability prediction node initialized. Waiting for scan "
               "inputs...\033[0m\n";
}

void TravPredictionNode::loadConfig() {

  cfg_.lidarscan_topic =
      this->declare_parameter<std::string>("node.lidarscan_topic", "/velodyne_points");
  cfg_.pose_update_rate = this->declare_parameter<double>("node.pose_update_rate", 10.0);
  cfg_.map_pub_rate = this->declare_parameter<double>("node.map_publish_rate", 10.0);
  cfg_.remove_backpoints =
      this->declare_parameter<bool>("node.remove_backpoints", true);
  cfg_.debug_mode = this->declare_parameter<bool>("node.debug_mode", false);
}

void TravPredictionNode::initializePubSubs() {

  sub_lidarscan_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      cfg_.lidarscan_topic,
      rclcpp::SensorDataQoS().keep_last(1),
      std::bind(&TravPredictionNode::lidarScanCallback, this, std::placeholders::_1));
  pub_downsampled_scan_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/lesta/prediction/scan_downsampled", 1);
  pub_filtered_scan_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/lesta/prediction/scan_filtered", 1);
  pub_rasterized_scan_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/lesta/prediction/scan_rasterized", 1);
  pub_heightmap_ = this->create_publisher<grid_map_msgs::msg::GridMap>(
      "/lesta/prediction/heightmap", 1);
  pub_travmap_ = this->create_publisher<grid_map_msgs::msg::GridMap>(
      "/lesta/prediction/traversability", 1);
}

void TravPredictionNode::initializeTimers() {

  pose_update_timer_ = this->create_wall_timer(
      std::chrono::duration<double>(1.0 / cfg_.pose_update_rate),
      std::bind(&TravPredictionNode::updateMapOrigin, this));
  map_publish_timer_ = this->create_wall_timer(
      std::chrono::duration<double>(1.0 / cfg_.map_pub_rate),
      std::bind(&TravPredictionNode::publishMaps, this));

  // Timers are started when the first pointcloud arrives (as in the ROS 1 version)
  pose_update_timer_->cancel();
  map_publish_timer_->cancel();
}

void TravPredictionNode::lidarScanCallback(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {

  if (!lidarscan_received_) {
    lidarscan_received_ = true;
    frame_id_.sensor = msg->header.frame_id;
    pose_update_timer_->reset();
    std::cout << "\033[1;32m[lesta_ros::TravPredictionNode]: Pointcloud Received! "
              << "Use LiDAR scans for traversability prediction... \033[0m\n";
  }

  // 1. Get transform matrix using tf tree
  geometry_msgs::msg::TransformStamped sensor2base, base2map;
  if (!tf_.lookupTransform(frame_id_.robot, frame_id_.sensor, sensor2base) ||
      !tf_.lookupTransform(frame_id_.map, frame_id_.robot, base2map))
    return;

  // 2. Convert ROS msg to PCL data
  auto scan_raw = pcl::make_shared<pcl::PointCloud<Laser>>();
  pcl::fromROSMsg(*msg, *scan_raw);

  // 3. Preprocess scan data: ready for terrain mapping
  auto scan_preprocessed = preprocessScan(scan_raw, sensor2base, base2map);
  if (!scan_preprocessed)
    return;

  // 4. Terrain mapping
  auto transform_sensor2map = TransformOps::multiplyTransforms(sensor2base, base2map);
  Eigen::Vector3f sensor_origin(transform_sensor2map.transform.translation.x,
                                transform_sensor2map.transform.translation.y,
                                transform_sensor2map.transform.translation.z);
  auto measured_indices = terrainMapping(scan_preprocessed, sensor_origin);

  // 5. Feature extraction
  feature_extractor_->extractFeatures(mapper_->getHeightMap(), measured_indices);

  // 6. Traversability estimation
  trav_estimator_->estimateTraversability(mapper_->getHeightMap(), measured_indices);

  // 7. Start periodic publishing after the first successful map update
  if (map_publish_timer_->is_canceled()) {
    map_publish_timer_->reset();
  }
}

pcl::PointCloud<Laser>::Ptr
TravPredictionNode::preprocessScan(
    const pcl::PointCloud<Laser>::Ptr &scan_raw,
    const geometry_msgs::msg::TransformStamped &sensor2base,
    const geometry_msgs::msg::TransformStamped &base2map) {

  // 1. Transform pointcloud to base frame
  auto scan_base = PointCloudOps::applyTransform<Laser>(scan_raw, sensor2base);

  // 2. Publish downsampled scan
  auto scan_downsampled = PointCloudOps::downsampleVoxel<Laser>(scan_base, 0.4);
  publishDownsampledScan(scan_downsampled);

  // 2. Fast height filtering
  auto scan_preprocessed = pcl::make_shared<pcl::PointCloud<Laser>>();
  mapper_->fastHeightFilter(scan_base, scan_preprocessed);

  // 3. Pass through filter
  auto range = mapper_->getHeightMap().getLength() / 2.0;
  scan_preprocessed =
      PointCloudOps::passThrough<Laser>(scan_preprocessed, "x", -range.x(), range.x());
  scan_preprocessed =
      PointCloudOps::passThrough<Laser>(scan_preprocessed, "y", -range.y(), range.y());

  // (Optional) Remove remoter points
  if (cfg_.remove_backpoints)
    scan_preprocessed =
        PointCloudOps::filterAngle2D<Laser>(scan_preprocessed, -135.0, 135.0);

  // 4. Transform pointcloud to map frame
  scan_preprocessed = PointCloudOps::applyTransform<Laser>(scan_preprocessed, base2map);

  if (scan_preprocessed->empty())
    return nullptr;

  // 5. Publish filtered scan
  publishFilteredScan(scan_preprocessed);

  return scan_preprocessed;
}

std::vector<grid_map::Index>
TravPredictionNode::terrainMapping(const pcl::PointCloud<Laser>::Ptr &cloud_input,
                                   const Eigen::Vector3f &sensor_origin) {

  // 1. Rasterize scan and height mapping
  auto cloud_rasterized = mapper_->heightMapping(cloud_input);

  // 2. Publish rasterized scan
  publishRasterizedScan(cloud_rasterized);

  // 3. Raycasting to remove dynamic obstacles
  mapper_->raycasting(sensor_origin, cloud_rasterized);

  // 4. Get measured indices
  return getMeasuredIndices(mapper_->getHeightMap(), cloud_rasterized);
}

std::vector<grid_map::Index>
TravPredictionNode::getMeasuredIndices(const HeightMap &map,
                                       const pcl::PointCloud<Laser>::Ptr &input_scan) {
  std::vector<grid_map::Index> indices;
  indices.reserve(input_scan->size());
  for (const auto &point : input_scan->points) {
    grid_map::Position position(point.x, point.y);
    grid_map::Index index;
    if (map.getIndex(position, index))
      indices.push_back(index);
  }
  return indices;
}

void TravPredictionNode::publishDownsampledScan(
    const pcl::PointCloud<Laser>::Ptr &scan) {
  sensor_msgs::msg::PointCloud2 cloud_msg;
  pcl::toROSMsg(*scan, cloud_msg);
  pub_downsampled_scan_->publish(cloud_msg);
}

void TravPredictionNode::publishFilteredScan(
    const pcl::PointCloud<Laser>::Ptr &scan) {
  sensor_msgs::msg::PointCloud2 cloud_msg;
  pcl::toROSMsg(*scan, cloud_msg);
  pub_filtered_scan_->publish(cloud_msg);
}

void TravPredictionNode::publishRasterizedScan(
    const pcl::PointCloud<Laser>::Ptr &scan) {
  sensor_msgs::msg::PointCloud2 cloud_msg;
  pcl::toROSMsg(*scan, cloud_msg);
  pub_rasterized_scan_->publish(cloud_msg);
}

void TravPredictionNode::publishHeightmap(const HeightMap &map) {
  std::vector<std::string> layers = map.getBasicLayers();

  auto msg = grid_map::GridMapRosConverter::toMessage(map, layers);
  pub_heightmap_->publish(std::move(msg));
}

void TravPredictionNode::publishTravMap(const HeightMap &map) {
  std::vector<std::string> layers = map.getBasicLayers();
  layers.push_back(height_mapping::layers::Height::ELEVATION_VARIANCE);
  layers.push_back(lesta::layers::Feature::STEP);
  layers.push_back(lesta::layers::Feature::SLOPE);
  layers.push_back(lesta::layers::Feature::ROUGHNESS);
  layers.push_back(lesta::layers::Feature::CURVATURE);
  layers.push_back(lesta::layers::Feature::NORMAL_X);
  layers.push_back(lesta::layers::Feature::NORMAL_Y);
  layers.push_back(lesta::layers::Feature::NORMAL_Z);
  layers.push_back(lesta::layers::Traversability::BINARY);
  layers.push_back(lesta::layers::Traversability::PROBABILITY);

  auto msg = grid_map::GridMapRosConverter::toMessage(map, layers);
  pub_travmap_->publish(std::move(msg));
}

void TravPredictionNode::updateMapOrigin() {

  // 1. Get transform matrix using tf tree
  geometry_msgs::msg::TransformStamped base2map;
  if (!tf_.lookupTransform(frame_id_.map, frame_id_.robot, base2map))
    return;

  // 2. Update map origin
  auto robot_position = grid_map::Position(base2map.transform.translation.x,
                                           base2map.transform.translation.y);
  mapper_->moveMapOrigin(robot_position);
}

void TravPredictionNode::publishMaps() {

  publishHeightmap(mapper_->getHeightMap());
  publishTravMap(mapper_->getHeightMap());
}
} // namespace lesta_ros

int main(int argc, char **argv) {

  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<lesta_ros::TravPredictionNode>());
  rclcpp::shutdown();

  return 0;
}

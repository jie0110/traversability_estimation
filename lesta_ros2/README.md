# lesta_ros2

LeSTA 的 ROS 2 功能包（对应 ROS 1 的 `lesta` 包）。提供自监督可通行性学习的
标签生成、可通行性预测与可通行性建图三个节点。

## 节点与话题

### label_generation_node

| 类型 | 名称 | 说明 |
| --- | --- | --- |
| 订阅 | `/velodyne/points`（可配置） | `sensor_msgs/PointCloud2` |
| 发布 | `/lesta/label_generation/scan_filtered` | 过滤后的点云 |
| 发布 | `/lesta/label_generation/scan_downsampled` | 降采样点云（可视化） |
| 发布 | `/lesta/label_generation/scan_rasterized` | 栅格化点云 |
| 发布 | `/lesta/label_generation/map_labeled` | 带特征/标签字段的点云 |
| 发布 | `/lesta/label_generation/mapping_region` | 地图范围 `Marker` |
| 服务 | `/lesta/save_label_map` | `lesta_ros2/srv/SaveTrainingData` |

### trav_prediction_node

| 类型 | 名称 | 说明 |
| --- | --- | --- |
| 订阅 | `/velodyne/points`（可配置） | `sensor_msgs/PointCloud2` |
| 发布 | `/lesta/prediction/scan_filtered` / `scan_downsampled` / `scan_rasterized` | 可视化点云 |
| 发布 | `/lesta/prediction/heightmap` | `grid_map_msgs/GridMap` |
| 发布 | `/lesta/prediction/traversability` | `grid_map_msgs/GridMap` |

### trav_mapping_node

| 类型 | 名称 | 说明 |
| --- | --- | --- |
| 订阅 | `/velodyne/points`（可配置） | `sensor_msgs/PointCloud2` |
| 发布 | `/lesta/mapping/scan_filtered` / `scan_downsampled` / `scan_rasterized` | 可视化点云 |
| 发布 | `/lesta/mapping/traversability` | 带 log-odds 图层的点云 |
| 发布 | `/lesta/mapping/mapping_region` | 地图范围 `Marker` |

## 参数

各节点参数位于 `config/*.yaml`，使用 ROS 2 参数文件格式（`/**/ros__parameters`）。
参数名与 ROS 1 版本相同（如 `height_mapper.map_length_x`、`node.lidarscan_topic`），
另外：

- `traversability_network.model_path` / `traversability_mapper.model_path`
  支持 `~`、`$HOME`、`${HOME}` 前缀。
- `frame_id.sensor_frame` 无需配置，节点会使用第一帧点云的 `frame_id`。

## 编译与运行

```bash
cd ~/terrain_analysis/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select height_mapping_core lesta_ros2
source install/setup.bash

ros2 launch lesta_ros2 label_generation.launch.py
ros2 launch lesta_ros2 traversability_mapping.launch.py
ros2 launch lesta_ros2 traversability_prediction.launch.py
```

## 注意

- LibTorch 是外部依赖（不是 rosdep 包）；若 `pip` 安装了 PyTorch，CMake 会自动定位。
- 运行时需要 TF：`map → base_link → <sensor frame>`。
- 需要真实模型文件（TorchScript）。`trav_prediction_node` / `trav_mapping_node`
  在模型加载失败时会抛出异常并退出。

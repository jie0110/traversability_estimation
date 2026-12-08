# height_mapping_core

基于 `grid_map_core` 与 PCL 的高程图核心库，用于 LeSTA 的 ROS 2 版本。

- 从 ROS 1 的 `height_mapping_core` 移植：源码基本不变，构建系统改为 `ament_cmake`。
- 不依赖任何 ROS 接口，仅依赖 `grid_map_core`、Eigen 与 PCL。
- 对外导出 CMake 目标 `height_mapping_core`。

```bash
cd ~/terrain_analysis/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select height_mapping_core
```

主要接口（`include/height_mapping_core/height_mapping_core.h`）：

- `height_mapping::HeightMap`（继承 `grid_map::GridMap`）
- 高度估计器：`StatMeanEstimator`、`KalmanEstimator`、`MovingAverageEstimator`
- `FastHeightFilter`、`HeightMapRaycaster`

# height_mapping_core

基于 `grid_map_core` 与 PCL 的高程图核心库。

- 不依赖任何 ROS 接口，仅依赖 `grid_map_core`、Eigen 与 PCL。
- 对外导出 CMake 目标 `height_mapping_core`。

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select height_mapping_core
```

主要接口（`include/height_mapping_core/height_mapping_core.h`）：

- `height_mapping::HeightMap`（继承 `grid_map::GridMap`）
- 高度估计器：`StatMeanEstimator`、`KalmanEstimator`、`MovingAverageEstimator`
- `FastHeightFilter`、`HeightMapRaycaster`

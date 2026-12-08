# 可穿越性评估

本项目提供基于 LiDAR 的可通行性标签生成、实时预测与建图，以及基于 PCD 和位姿文件的离线建图。

## 包含的功能包

| 功能包 | 说明 |
| --- | --- |
| `height_mapping_core` | 基于 `grid_map_core` 和 PCL 的高程图核心库 |
| `lesta_ros2` | 标签生成、实时预测、实时建图和离线 PCD 建图，以及自定义服务 `SaveTrainingData` |
| `pylesta` | 独立安装的 Python 训练工具 |

## 依赖

- ROS 2 Humble（已安装 `ros-humble-grid-map*`、`ros-humble-pcl-conversions` 等）
- PCL（1.12）
- LibTorch（PyTorch C++ API）。CMake 会按以下顺序查找：
  1. `/opt/libtorch`（如 `find_package` 能找到）
  2. Python 包中的 LibTorch（自动执行 `python3 -c "import torch; print(torch.utils.cmake_prefix_path)"`）
  3. 通过 `-DTorch_DIR=...` / `-DCMAKE_PREFIX_PATH=...` 指定

## 编译

```bash
cd ~/terrain_analysis/lesta_ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

也可以只编译某个包：

```bash
colcon build --symlink-install --packages-select height_mapping_core lesta_ros2
```

训练工具由 pip 单独管理，`colcon build` 会跳过它。在工作区根目录运行 `python3 -m pip install -e src/pylesta`。训练命令见 [pylesta 使用说明](pylesta/README.md)。

## 运行

```bash
# 1. 标签生成（自监督训练数据）
ros2 launch lesta_ros2 label_generation.launch.py

# 2. 可通行性建图
ros2 launch lesta_ros2 traversability_mapping.launch.py

# 3. 可通行性预测（实时）
ros2 launch lesta_ros2 traversability_prediction.launch.py
```

三个节点分别通过 `/lesta/label_generation/...`、`/lesta/mapping/...` 和
`/lesta/prediction/...` 发布结果。当前配置订阅 `/lio/cloud_base`，使用 `base` 作为机器人坐标系、`map` 作为地图坐标系。

### 从 PCD 和位姿文件离线建图

在已加载 `install/setup.bash` 的终端运行。

```bash
ros2 launch lesta_ros2 offline_trav_mapping.launch.py \
  pcd_dir:="$HOME/terrain_analysis/all_z_up" \
  pose_file:="$HOME/terrain_analysis/all_z_up/alidarstate.txt" \
  model_path:="$HOME/terrain_analysis/lesta_ros2_ws/src/lesta_ros2/checkpoints/20251120_093925/epoch_12.pt" \
  output_pcd:="$HOME/terrain_analysis/lesta_ros2_ws/trav_map.pcd"
```

- PCD 按 `0.pcd`、`1.pcd` 等从零编号，点坐标位于传感器或基座坐标系。位姿文件的第一个数据行对应 `0.pcd`，每行格式为 `timestamp x y z qx qy qz qw`，表示点云坐标系到地图坐标系的变换。支持尾部附加列，空行和以 `#` 开头的行不计入编号。省略 `pose_file` 时读取 `pcd_dir/alidarstate.txt`。
- 任务读取本地文件，逐帧计算局部高程、地形特征和可通行性，将每帧结果拼接到同一个二进制 PCD。输出字段为 `x y z intensity`。默认 `intensity` 是可通行概率，传入 `output_mode:=binary` 可输出 0 或 1。处理结束后节点退出，按 Ctrl+C 可尝试保存已累计的有效结果。
- 使用 `ros2 launch lesta_ros2 offline_trav_mapping.launch.py --show-args` 查看扫描范围、高度阈值、地图尺寸、分辨率和 PCA 半径等可调参数。需要试跑前 N 帧时，可以将位姿文件的前 N 个数据行另存，并通过 `pose_file` 指定该文件。

### 保存标注地图（训练数据）

```bash
ros2 service call /lesta/save_label_map lesta_ros2/srv/SaveTrainingData \
  "{filename: 'training_set', directory: ''}"
```

- `filename` 为空时使用时间戳命名（`labelmap_<时间>.pcd`）。
- `directory` 为空时保存到已安装的 `lesta_ros2` 包的 share 目录。
- `directory` 支持 `~` 前缀；路径不存在时不会自动创建。

### 模型路径

实时预测和建图在 `lesta_ros2/config/trav_prediction_node.yaml` 和
`lesta_ros2/config/trav_mapping_node.yaml` 中配置 TorchScript 模型路径。
`model_path` 支持 `~`、`$HOME` 和 `${HOME}` 前缀，换工作区位置时请更新 YAML 中的路径。

## 已验证

在 ROS 2 Humble + PCL 1.12 + LibTorch 2.11 环境下：

- `colcon build` 全量编译通过。
- `label_generation_node`：接收合成点云 + TF → 发布 `/lesta/label_generation/map_labeled`
  （含各特征/标签字段）→ 调用 `/lesta/save_label_map` 成功写出 `.pcd`。
- `trav_prediction_node`：加载 TorchScript 模型 → 以 10 Hz 发布
  `/lesta/prediction/traversability`（`grid_map_msgs/GridMap`，含全部图层）。
- `trav_mapping_node`：发布 `/lesta/mapping/traversability` 点云（含 log-odds 图层）。

## 参考

本项目基于 [LeSTA](https://github.com/Ikhyeon-Cho/LeSTA)，上游源码署名为 Ikhyeon Cho（Korea University ISR Lab）。本项目包含 ROS 2 适配、离线建图和工作区集成等修改。许可证见 [Apache License 2.0](lesta_ros2/LICENSE)。

Ikhyeon Cho 和 Woojin Chung，*Learning Self-Supervised Traversability With Navigation Experiences of Mobile Robots: A Risk-Aware Self-Training Approach*，IEEE Robotics and Automation Letters，2024。 [论文 DOI](https://doi.org/10.1109/LRA.2024.3376148)

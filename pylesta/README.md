# pylesta

用于读取点云训练数据、训练可通行性模型并导出 TorchScript 的 Python 工具。

## 安装与训练

在 ROS 2 工作区根目录执行。

```bash
python3 -m pip install -e src/pylesta
cd src/pylesta
python3 tools/train.py --config configs/lesta.yaml --dataset /path/to/training_set.pcd
```

训练所需的 Python 依赖在训练环境中单独安装。训练配置位于 `configs/lesta.yaml`，默认将日志和模型分别写入 `logs/` 和 `checkpoints/`。

项目来源和论文见[仓库 README](../README.md#参考)。

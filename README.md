# RoboMaster 飞镖 MuJoCo 仿真 · v5.0 正式数据集

**1,152 个仿真场景，9,471 条有效样本。** 每条样本记录同一控制拍的 24 个视觉惯性特征和 6 个教师标签。教师为 [v4.8](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v4.8) 的 `lazy` 融合预设。

[训练集](data/train.csv) · [验证集](data/validation.csv) · [场景索引](data/scenarios.csv) · [完整时间轴](data/ticks.csv) · [字段定义](schema.json) · [数据卡](docs/DATA_CARD.md)

| 分区 | 运动家族 | 场景 | 控制拍 | 有效样本 | 其中全零标签 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 训练 | 64 | 1,024 | 15,375 | 8,376 | 699 |
| 验证 | 8 | 128 | 1,927 | 1,095 | 98 |
| 合计 | 72 | 1,152 | 17,302 | 9,471 | 797 |

## 下载与校验

从本页 **Code → Download ZIP** 下载并解压。四张 CSV 共约 3.94 MiB，统一采用 UTF-8 编码。进入含有 `verify.py` 的目录，使用 Python 3.9 或更高版本运行以下命令，无需安装 MuJoCo 或其他依赖。

```bash
python verify.py
```

输出 `PASS` 表示文件校验值、分区、场景索引、时间轴和样本一致性检查通过。[SHA256SUMS](SHA256SUMS) 覆盖四张 CSV 和字段定义。

## 读表时注意

- **输入与标签分列。** 以 [schema.json](schema.json) 的 `features` 和 `labels` 为准。其余 5 列用于定位和核对样本。
- **全零标签仍然有效。** 另有 7,831 个控制拍没有标签，仅在时间轴中保留位置。不要将它们填成零样本。
- **保留原分区。** 训练与验证的家族互不重叠。验证场景已用于 [33 组历史实验](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/main/experiments)，不适合作为全新独立测试集。

v5.0 发布数据和校验工具。需要运行仿真可分别获取 [v4.0 仿真端](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v4.0) 和 [v4.9 控制端](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v4.9)。v4.9 随包权重沿用早期实验结果，不能归为本数据集的训练成果。

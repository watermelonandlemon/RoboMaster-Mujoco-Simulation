# v4.1 至 v4.7 在哪些场景上表现不同？

**v4.2 净多命中 1 场。** 和 v4.1 逐场配对后，112 场双方都命中，9 场双方都未命中，4 场只有 v4.2 命中，3 场只有 v4.1 命中。

![各版本相对 v4.1 的独有命中与失去的命中，单位为场](paired.png)

七种控制器统一关闭姿态辅助。比较基准为这套条件下的 v4.1，每行使用相同的 128 个场景。

| 版本 | 算法 | 命中 | 命中率 | 仅该版本命中 | 仅 v4.1 命中 |
| --- | --- | ---: | ---: | ---: | ---: |
| [v4.1](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v4.1) | 纯追踪 | 115/128 | 89.84% | — | — |
| [v4.2](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v4.2) | 前置追踪 | 116/128 | 90.62% | 4 | 3 |
| [v4.3](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v4.3) | 比例导引 | 110/128 | 85.94% | 5 | 10 |
| [v4.4](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v4.4) | 增广比例导引 | 110/128 | 85.94% | 5 | 10 |
| [v4.5](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v4.5) | 零控脱靶量制导 | 110/128 | 85.94% | 4 | 9 |
| [v4.6](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v4.6) | 模型预测控制 | 102/128 | 79.69% | 4 | 17 |
| [v4.7](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v4.7) | 滑模制导 | 114/128 | 89.06% | 2 | 3 |

## 两处容易误读的差异

- **v4.1 有两行成绩。** 上表的 `v4.1` 为 115 场。保留默认姿态辅助的 `v4.1_native` 为 113 场。后者单列，避免把辅助条件的改变算入算法差异。
- **相同总数可以来自不同场景。** v4.3、v4.4、v4.5 都命中 110 场。v4.3 和 v4.4 的逐场结果及记录的控制输出一致，v4.5 的命中分布则不同。这个观察只适用于本次配置和样本。

[实验目录](../) · [配置汇总](../04_统一仿真实验结果/summary.csv) · [逐场明细](../04_统一仿真实验结果/episodes.csv)

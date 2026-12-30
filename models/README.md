# v4.9 模型目录

`--model` 使用表中的简称。`legacy48` 对应早期的 `neuro_policy.npz`，与 `mlp_m` 是两个不同的文件。默认模型为 `mlp_512`。选中一个文件后，控制端会在第一次需要推理时才加载它。

| 简称 | 类型 | 模型文件 | SHA-256 前 12 位 |
| --- | --- | --- | --- |
| `mlp_512` | 多层感知机 | [neuro_policy_mlp_512.npz](neuro_policy_mlp_512.npz) | `9b59b91e6b4f` |
| `mlp_256` | 多层感知机 | [neuro_policy_mlp_256.npz](neuro_policy_mlp_256.npz) | `f17b35a9b364` |
| `mlp_128` | 多层感知机 | [neuro_policy_mlp_128.npz](neuro_policy_mlp_128.npz) | `f7ed38eb6fe7` |
| `mlp_64` | 多层感知机 | [neuro_policy_mlp_64.npz](neuro_policy_mlp_64.npz) | `e8058f8f8be1` |
| `mlp_l` | 多层感知机 | [neuro_policy_mlp_l.npz](neuro_policy_mlp_l.npz) | `837f212fc24f` |
| `mlp_m` | 多层感知机 | [neuro_policy_mlp_m.npz](neuro_policy_mlp_m.npz) | `5a492f9851f1` |
| `mlp_s` | 多层感知机 | [neuro_policy_mlp_s.npz](neuro_policy_mlp_s.npz) | `29aeb4e91c6f` |
| `legacy48` | 多层感知机 | [neuro_policy.npz](neuro_policy.npz) | `45cb0faf9916` |
| `tcn_s` | 时序卷积网络 | [neuro_policy_tcn_s.npz](neuro_policy_tcn_s.npz) | `e3b972b894c9` |
| `tcn_m` | 时序卷积网络 | [neuro_policy_tcn_m.npz](neuro_policy_tcn_m.npz) | `f64a647d07e2` |
| `tcn_l` | 时序卷积网络 | [neuro_policy_tcn_l.npz](neuro_policy_tcn_l.npz) | `d4243f58a775` |
| `lnn_s` | 液态神经网络 | [neuro_policy_lnn_s.npz](neuro_policy_lnn_s.npz) | `7ca567cc5002` |
| `lnn_m` | 液态神经网络 | [neuro_policy_lnn_m.npz](neuro_policy_lnn_m.npz) | `324592c60d61` |
| `lnn_l` | 液态神经网络 | [neuro_policy_lnn_l.npz](neuro_policy_lnn_l.npz) | `5b808b275a84` |
| `linear` | 线性回归 | [neuro_policy_linear.npz](neuro_policy_linear.npz) | `4bd2c431c240` |
| `knn` | 近邻回归 | [neuro_policy_knn.npz](neuro_policy_knn.npz) | `b0504266ff11` |
| `rbf` | 径向基函数回归 | [neuro_policy_rbf.npz](neuro_policy_rbf.npz) | `5e4772238a5e` |

## 权重来源

以上文件沿用本项目既有的 MuJoCo 仿真实验权重，发布时逐文件核对了完整 SHA-256。前 14 个文件是神经网络，末三项是回归对照。训练记录不足以将每个文件对应到唯一的数据划分及训练批次，不能将整套文件视为数据修复后的重训结果。

模型只包含 NumPy 数组。显示名称源自历史文件名，具体计算见 [neuro_policies.py](../neuro_policies.py)。每个模型都使用相同的输入和输出接口。单模型模式仍保留公共的观测处理、控制时序和输出约束。

`demo.py` 会将实际加载文件的完整哈希与包内对应文件核对。模型未加载时，日志不会为它补写加载记录。详见[模型调用检查](../docs/VALIDATION.md#检查模型调用)。

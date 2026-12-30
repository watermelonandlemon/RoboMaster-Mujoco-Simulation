# RoboMaster 飞镖 MuJoCo 仿真 · v4.9

**v4.9 在 [v4.8 综合控制器](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v4.8) 的基础上加入了模型推理。** 默认使用 MLP-512 与 v4.8 专家混合的策略，也可以单独运行某个模型做对照。控制端只订阅图像和 IMU 数据，使用 NumPy 在本机推理。

[随包模型](#随包模型) · [快速开始](#快速开始) · [检查模型调用](docs/VALIDATION.md#检查模型调用)

## 同一移动靶，两种运行模式

![v4.9 同一场景的两次运行，左侧默认混合，右侧单独运行 MLP-512](docs/comparison.gif)

| 模式 | 选择的模型 | 控制拍 | 实际推理 | 本回合结果 |
| --- | --- | ---: | ---: | --- |
| 默认混合 `hybrid` | MLP-512 | 14 | 0 次 | 专家接管，1.3118 s 首次接触 |
| 单模型 `model` | MLP-512 | 21 | 7 次 | 未命中 |

两次仿真都使用移动靶种子 `20261215`。左侧在首次接触时定格，右侧在最接近靶标时定格。结果来自仿真端完整回合的碰撞记录。

**为什么默认模式命中了，推理次数却是零？** 混合模式允许专家接管。本回合的 7 个跟踪拍都走了专家分支，模型文件没有加载，因此这次命中不能归功于 MLP-512。单个场景也无法说明哪种策略总体更好。

## 随包模型

[`models/`](models/) 包含 **14 个神经网络文件和 3 个回归对照文件**。无需额外下载权重或安装 PyTorch、CUDA。

| 类型 | `--model` 可选名称 | 文件数 |
| --- | --- | ---: |
| 多层感知机 MLP | `legacy48`、`mlp_s`、`mlp_m`、`mlp_l`、`mlp_64`、`mlp_128`、`mlp_256`、`mlp_512`（默认） | 8 |
| 时序卷积网络 TCN | `tcn_s`、`tcn_m`、`tcn_l` | 3 |
| 液态神经网络 LNN | `lnn_s`、`lnn_m`、`lnn_l` | 3 |
| 回归对照 | `linear`、`knn`、`rbf` | 3 |

`--model` 选择权重文件，`--mode` 决定是否允许专家混合。只改模型名时仍按默认混合策略运行。

在[同场景单模型对照](docs/VALIDATION.md#单模型运行记录)中，17 个模型都实际完成了推理，只有回归模型 `rbf` 命中。14 个神经网络在该场景中均未命中。[查看文件对应表与权重来源](models/README.md)

## 快速开始

推荐使用 Windows x64 和 Python 3.12。在同一台电脑上准备两个目录，各打开一个 PowerShell 窗口。

| 窗口 | 下载内容 | 所在目录 |
| --- | --- | --- |
| A | [下载 v4.0 仿真端 ZIP](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/archive/refs/tags/v4.0.zip) | 包含 `main.py`、`model.xml` 的目录 |
| B | 当前版本的控制端 | 包含 `active.py`、`guidance.py` 的目录 |

**首次安装**时，在两个窗口各执行一次以下命令。两个工程各用自己的 `requirements.txt`。控制端运行只需 NumPy，仿真端还需要 Tk 和支持 OpenGL 的显卡驱动。

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
```

### 运行演示

下载解压后，包含 `active.py` 的根目录就是控制端工程。两个目录独立放置，保留控制端内的 `models` 文件夹。以下命令在窗口 B 运行，示例假定两个解压目录并排放置。

```powershell
$sim = "..\RoboMaster-Mujoco-Simulation-4.0"
.\.venv\Scripts\python.exe demo.py $sim
.\.venv\Scripts\python.exe demo.py $sim --mode model --model mlp_512
```

两条命令分别复现左、右回合。程序自动启动两端，无窗口运行，终端显示模型加载状态、实际推理次数、执行分支和命中结果。每次的记录单独保存在 `runs/demo_*/`。

要查看模型名或更换模型，可在同一窗口运行以下命令。

```powershell
.\.venv\Scripts\python.exe active.py --list-models
.\.venv\Scripts\python.exe demo.py $sim --mode model --model tcn_s
```

### 图形模式

**1. 在窗口 A 启动仿真端。**

```powershell
.\.venv\Scripts\python.exe main.py
```

等控制面板出现，保持暂停。图形模式默认使用固定目标。想观察移动靶时，选择「随机移动」，点击「应用参数并重置」。

**2. 在窗口 B 启动控制端。**

```powershell
.\.venv\Scripts\python.exe active.py
```

看到 `[4.9] hybrid / mlp_512` 后，在窗口 A 点击「运行 Run」。图形模式下也可给 `active.py` 添加 `--mode model --model mlp_512`。切换时先暂停仿真，用 `Ctrl+C` 停止旧控制端，重置仿真后再启动新控制端。

## 默认混合模式的机载视角

![默认混合模式的同一回合，外部跟拍、机载相机和飞镖高度](运行效果图.gif)

画面来自上方左侧的同一回合。外部相机、机载图像、控制力及高度曲线均按仿真时间对齐。[动图与模型来源](docs/ASSETS.md)

## 实验范围

v4.9 探索用模仿学习复现专家在仿真中的动作。历史实验曾用 v4.8 的 `lazy` 预设生成监督标签。随包文件来自既有仿真工程，各文件与具体训练批次的对应关系尚未全部核实。本版保留原权重，未重新训练。

历史对照覆盖 8 个运动家族的 128 个验证场景。默认混合与将模型输出缩放为零的对照在这批场景中的命中结果和物理记录逐场相同。这批数据没有显示网络带来独立的命中增益，结论只适用于相应的 MuJoCo 仿真条件。

## 工程目录

| 路径 | 用途 |
| --- | --- |
| [demo.py](demo.py) | 启动一次仿真并核对结果与模型记录 |
| [active.py](active.py) | 控制端入口与运行选项 |
| [vision_imu.py](vision_imu.py) · [feature_schema.py](feature_schema.py) | 视觉惯性状态估计与特征定义 |
| [guidance.py](guidance.py) | 混合策略、专家分支和输出约束 |
| [neuro_policies.py](neuro_policies.py) · [models/](models/) | 模型目录、加载和 NumPy 推理 |
| [policy_identity.py](policy_identity.py) · [event_log.py](event_log.py) | 模型加载记录与逐拍事件 |
| [tests/](tests/) | 自动化测试 |

[运行检查与常见问题](docs/VALIDATION.md)

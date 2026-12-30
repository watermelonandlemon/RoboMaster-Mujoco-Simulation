# RoboMaster 飞镖 MuJoCo 仿真 · v4.8

**v4.8 是视觉惯性综合制导控制端（project02）。** 在同一套视觉和 IMU 状态估计下，加权组合 PP、前置追踪、PN、APN、ZEM、MPC 和滑模制导七种方法。通过 `--profile` 切换五套权重与配套参数，默认使用 `lazy`。

下载后，包含 `active.py` 的根目录就是控制端。请另行下载 [v4.0 仿真端](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v4.0)，保持两个目录独立，无需合并或改名。

## 五种预设

| 预设 | 设计侧重 | 本次仿真首次接触 |
| --- | --- | ---: |
| `lazy`（默认） | 最小干预，减少不必要的修正 | 1.3118 s |
| `robust` | 鲁棒性，侧重应对观测波动和靶标运动变化 | 1.3152 s |
| `accuracy` | 精度，侧重减小末端偏差 | 1.3138 s |
| `terminal` | 末段修正，侧重接近目标时的调整 | 1.3136 s |
| `peak` | 峰值限制，侧重控制单拍主动力峰值 | 1.3212 s |

![五种预设在同一随机移动靶场景中的同步回放](docs/profiles.gif)

五个画面分别来自五次独立运行，场景种子均为 `20261215`。每格停在该预设首次接触靶标的时刻。表中时间是仿真时间，单个场景只能展示运行结果，不能据此比较总体命中率或给预设排名。

## 默认预设的机载视角

![v4.8 lazy 命中随机移动靶，左侧为外部跟拍，右侧为机载相机和高度曲线](运行效果图.gif)

`lazy` 回合共记录 40 帧机载图像和 14 个控制拍，其中 7 拍执行综合制导。仿真端在 **1.3118 秒**检测到首次接触并记录 `hit=True`。[查看判据和五档运行记录](docs/VALIDATION.md)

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

在窗口 B 执行以下命令。示例假定两个解压目录并排放置，请按实际位置填写仿真端路径。

```powershell
$sim = "..\RoboMaster-Mujoco-Simulation-4.0"
.\.venv\Scripts\python.exe demo.py $sim
```

默认重跑上图的 `lazy` 回合。切换预设时，在同一窗口使用 `--profile`，例如运行 `robust`。

```powershell
.\.venv\Scripts\python.exe demo.py $sim --profile robust
```

[五档依次运行命令](docs/VALIDATION.md#依次运行五种预设)会为每次演示单独启动仿真端和控制端。终端显示预设、控制拍数和命中结果，每个回合单独保存在 `runs/demo_*/`。无窗口演示不生成动图。

### 图形模式

**1. 在窗口 A 启动仿真端。**

```powershell
.\.venv\Scripts\python.exe main.py
```

等控制面板出现，保持暂停。图形模式默认使用固定目标。想观察移动靶时，选择「随机移动」，点击「应用参数并重置」。

**2. 在窗口 B 启动控制端。** 将 `lazy` 换成表中的任意预设名。

```powershell
.\.venv\Scripts\python.exe active.py --profile lazy
```

看到 `[4.8] 视觉惯性综合制导 (lazy)` 后，在仿真面板点击「运行 Run」。切换预设前暂停仿真，按 `Ctrl+C` 停止旧控制端，重置仿真后再启动所选预设。图形模式的初值可能与首页动图不同。

## 工作方式

仿真端通过本机 UDP 发送 `dart/image` 和 `dart/imu`。控制端结合图像中的绿色标记、IMU 和发射初值估计运动状态，不订阅仿真真值。传感器约以 30 Hz 更新，每 3 帧计算一次控制指令。五种预设共用一个 `ensemble` 入口，无需下载模型权重文件。

## 工程目录

| 路径 | 用途 |
| --- | --- |
| [demo.py](demo.py) | 一次性运行两端并读取仿真结果 |
| [active.py](active.py) | 启动、控制节拍与日志 |
| [vision_imu.py](vision_imu.py) | 图像处理和视觉惯性状态估计 |
| [guidance.py](guidance.py) | 七种基础控制律、五套预设与综合输出 |
| [simulator_link.py](simulator_link.py) · [sensor_v2.py](sensor_v2.py) | 本机通信与传感器协议 |
| [tests](tests/) | 控制端自动化测试 |

结果仅适用于当前 MuJoCo 场景及其理想化力和力矩输入。[运行检查与常见问题](docs/VALIDATION.md) · [动图与模型来源](docs/ASSETS.md)

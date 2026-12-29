# RoboMaster 飞镖 MuJoCo 仿真 · v4.4

**v4.4 是视觉惯性增广比例导引控制端（APN，project02）。** 下载解压后，包含 `active.py` 的根目录就是控制端工程。搭配 [v4.0 仿真端](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v4.0) 使用，两个目录分别运行，无需合并或改名。

## 随机移动靶命中演示

![v4.4 APN 默认配置命中随机移动靶，顶部标明增广增益为零，右侧为机载相机与高度曲线](运行效果图.gif)

本回合在仿真时间 **1.3070 秒**首次接触移动靶，仿真端记录为 `hit=True`。全程 14 个控制拍，其中 8 拍执行 APN 分支，低速回退 0 拍。左侧为外部跟拍，右侧为同一回合的机载相机画面和高度曲线。

**本版默认增广增益为 0.0。** 这次重新运行 v4.4 得到的逐拍指令和仿真轨迹与 [v4.3 PN](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v4.3) 在同一场景下完全一致。动图展示默认配置下的命中，无法据此判断增广项的效果。[查看判据和复现方法](docs/VALIDATION.md)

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

### 一条命令运行命中演示

两个环境安装好后，在窗口 B 执行下方命令。假设两个解压目录并排放置，如果仿真端目录名不同，请把引号内的路径换成实际目录。

```powershell
.\.venv\Scripts\python.exe demo.py "..\RoboMaster-Mujoco-Simulation-4.0"
```

程序会自动启动两端，使用与首页动图一致的场景设置，运行一个无窗口回合。终端会显示本回合的增广增益、控制拍数、低速回退次数和命中结果。记录保存在控制端的 `runs/demo_*/` 下。想看实时画面请使用下面的图形模式。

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

看到 `[4.4] 增广比例导引 APN（视觉惯性版）` 后，回到仿真面板点击「运行 Run」。控制端在终端输出状态，画面由窗口 A 显示。再跑一回合时先暂停并重置仿真。结束时在窗口 B 按 `Ctrl+C`。

## 工作方式

仿真端通过本机 UDP 发送 `dart/image` 和 `dart/imu`。控制端结合绿色标记、IMU 与发射初值估计运动状态，再将控制指令发回仿真端。控制端不订阅仿真真值。

v4.4 使用增广比例导引（Augmented Proportional Navigation，APN），保留低速纯追踪回退和末段修正，默认关闭辅助姿态控制。图形面板的初始设置与动图不同，可能触发低速回退。要复现首页场景，请使用 `demo.py`。

传感器按仿真时间约 30 Hz 更新，控制端每 3 帧计算一次。默认在 `logs/` 下按启动时间保存配置与遥测。`target_not_detected` 表示该时刻未检出目标，可以结合前后记录查看整个回合。

## 工程目录

| 路径 | 用途 |
| --- | --- |
| [demo.py](demo.py) | 一次性运行两端并读取仿真结果 |
| [active.py](active.py) | 启动、控制节拍与日志 |
| [vision_imu.py](vision_imu.py) | 图像处理和视觉惯性状态估计 |
| [guidance.py](guidance.py) | 增广比例导引、低速回退与末段修正 |
| [simulator_link.py](simulator_link.py) · [sensor_v2.py](sensor_v2.py) | 本机通信与传感器协议 |
| [tests](tests/) | 控制端自动化测试 |

结果仅适用于当前 MuJoCo 场景及其理想化力和力矩输入。[运行检查与常见问题](docs/VALIDATION.md) · [动图与模型来源](docs/ASSETS.md)

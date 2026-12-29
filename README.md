# RoboMaster 飞镖 MuJoCo 仿真 · v4.1

**v4.1 是视觉惯性纯追踪控制端（project02）。** 下载后，包含 `active.py` 的根目录就是控制端工程。搭配 [v4.0 仿真端](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v4.0) 使用，两个目录分别运行，无需合并或改名。

## 随机移动靶命中演示

![v4.1 纯追踪命中随机移动靶，左侧为外部跟拍，右侧为机载相机与飞镖高度](运行效果图.gif)

这个回合中，仿真端在 **1.6040 秒**记录到飞镖与靶标首次接触，判定 `hit=True`。左侧跟拍和右侧机载画面来自同一回合，顶部显示实际施加的主动控制力大小。动图已慢放，计时器显示仿真时间。单个回合仅用于演示。[查看命中判据和复现方法](docs/VALIDATION.md)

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

程序会自动启动两端，运行一个无窗口回合，打印命中或未命中结果，然后退出。记录保存在控制端的 `runs/demo_*/` 下。想看实时画面请使用下面的图形模式。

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

看到 `[4.1] 纯追踪法（视觉惯性版）` 后，回到仿真面板点击「运行 Run」。控制端在终端输出状态，画面由窗口 A 显示。再跑一回合时先暂停并重置仿真。结束时在窗口 B 按 `Ctrl+C`。

## 工作方式

仿真端通过本机 UDP 发送 `dart/image` 和 `dart/imu`。控制端结合图像中的绿色标记、IMU 和发射初值估计运动状态，按纯追踪法计算控制指令，再发回仿真端。默认启用辅助姿态控制，帮助靶标留在相机视野内。控制端不订阅仿真真值。

传感器按仿真时间约 30 Hz 更新，控制端每 3 帧计算一次。默认在 `logs/` 下按启动时间保存配置与遥测。`target_not_detected` 表示该时刻未检出目标，可以结合前后记录查看整个回合。

## 工程目录

| 路径 | 用途 |
| --- | --- |
| [demo.py](demo.py) | 一次性运行两端并读取仿真结果 |
| [active.py](active.py) | 启动、控制节拍与日志 |
| [vision_imu.py](vision_imu.py) | 图像处理和视觉惯性状态估计 |
| [guidance.py](guidance.py) | 纯追踪与辅助姿态控制 |
| [simulator_link.py](simulator_link.py) · [sensor_v2.py](sensor_v2.py) | 本机通信与传感器协议 |
| [tests](tests/) | 控制端自动化测试 |

结果仅适用于当前 MuJoCo 场景及其理想化力和力矩输入。[运行检查与常见问题](docs/VALIDATION.md) · [动图与模型来源](docs/ASSETS.md)

# RoboMaster 飞镖 MuJoCo 仿真 · v4.0

v4.0 提供可独立运行的仿真端 `project01`。在控制面板里可以调整初始条件和靶标运动方式，观察飞镖在重力与被动气动力作用下的运动，并将仿真状态记录为 CSV。

## 从 v3.0 到 v4.0

- 将被动气动力计算集成到仿真端，默认开启，单独运行时只需启动一个程序。
- 提供机载相机图像与 IMU 的 V2 数据接口。传感器按仿真时间约 30 Hz 更新，物理步长由场景文件定义。
- 新增独立的状态记录工具和无窗口批量运行入口。图形模式可以单独使用，无窗口闭环模式需要外部客户端。
- 支持模型所在目录包含中文和空格，场景按相对路径读取 51 个网格文件。

## 快速开始

推荐使用 Windows x64、带 Tk 的 Python 3.12 和支持 OpenGL 的显卡驱动。在仓库根目录打开 PowerShell，首次运行时安装依赖。

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
```

启动仿真。

```powershell
.\.venv\Scripts\python.exe project01\main.py
```

1. 等待 MuJoCo 场景和「RoboMaster」面板出现。仿真初始处于暂停状态。
2. 第一次可保留默认参数，点击「运行 Run」观察运动。
3. 需要重复实验时先暂停，修改参数后点击「应用参数并重置」，再点击「运行 Run」。

## 记录仿真状态

在仿真端启动后，另开一个 PowerShell 窗口，从同一仓库根目录运行以下命令。

```powershell
.\.venv\Scripts\python.exe project01\record_truth.py
```

记录器订阅 `dart/state`，将 CSV 写入 `var/truth/`。按 `Ctrl+C` 结束记录。该工具只观察仿真状态，适合对照回放数据与模型运动。

## 工程目录

| 路径 | 用途 |
| --- | --- |
| [project01/main.py](project01/main.py) | 程序入口和命令行选项 |
| [project01/model.xml](project01/model.xml) · [meshes](project01/meshes/) | 场景、物体与网格资源 |
| [project01/mujoco_sim.py](project01/mujoco_sim.py) · [aero.py](project01/aero.py) | 控制面板、物理仿真和被动气动力 |
| [project01/sensor_output.py](project01/sensor_output.py) · [sensor_v2.py](project01/sensor_v2.py) | 本机传感器输出与通信协议 |
| [project01/record_truth.py](project01/record_truth.py) | 状态记录工具 |
| [project01/headless.py](project01/headless.py) | 需配套 V2 客户端的无窗口模式 |

v4.0 只包含仿真端，仓库内的[历史演示动画](运行效果图.gif)来自 v3.7。仿真使用理想化的力和力矩输入，结果仅适用于本模型。

[运行检查与常见问题](docs/VALIDATION.md) · [资源来源](docs/ASSETS.md)

# RoboMaster 飞镖 MuJoCo 仿真 · v4.0

**v4.0 是独立的仿真端 `project01`。** 在图形面板中可以调整初始条件、切换靶标运动模式，观察飞镖在重力和被动气动力作用下的运动。单独运行只需启动一个程序。

![v4.0 固定目标仿真，左侧为外部跟拍，右侧为机载相机与高度曲线](运行效果图.gif)

这段动图使用图形模式的默认设置，目标固定，未接入控制器。左侧跟拍和右上角的机载视角由同一回合的仿真状态离屏渲染，右下角显示飞镖高度随时间的变化。画面约以 **1/4 速度**播放，计时器显示仿真时间。[查看演示说明](docs/VALIDATION.md#演示说明)

## 快速开始

推荐使用 Windows x64、带 Tk 的 Python 3.12 和支持 OpenGL 的显卡驱动。在仓库根目录打开 PowerShell，首次使用时先创建环境并安装依赖。

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
```

每次运行时执行以下命令。

```powershell
.\.venv\Scripts\python.exe project01\main.py
```

1. 等待 MuJoCo 场景和「RoboMaster」控制面板出现。仿真初始暂停。
2. 保留默认的「固定目标」设置，点击「运行 Run」观察自然飞行。
3. 需要重来时先暂停。可以改选「随机固定」「随机移动」或「末端移动」，点击「应用参数并重置」后再次运行。

## 如何搭配控制端

v4.0 提供公共仿真端。v4.1～v4.7 分别对应七个独立控制端，使用时**任选一个与 v4.0 搭配**，无需依次安装其他版本。

| 用途 | 所需目录 | 启动顺序 |
| --- | --- | --- |
| 单独观察仿真 | v4.0 的 `project01/` | 启动仿真端，点击运行 |
| 接入控制器 | v4.0 的 `project01/` 和所选版本的 `project02/` | 在同一台电脑先启动仿真端，再启动一个控制端，最后点击运行 |

控制端按版本单独发布。搭配时保留两个项目各自的目录和依赖，按所选控制端的说明启动。仿真端通过本机 UDP 提供 `dart/image` 与 `dart/imu`，传感器按仿真时间约 30 Hz 更新。

## 记录仿真状态

启动仿真端后，另开一个 PowerShell 窗口，在同一仓库根目录运行以下命令。

```powershell
.\.venv\Scripts\python.exe project01\record_truth.py
```

记录器订阅 `dart/state`，将仿真状态写入 `var/truth/` 下的 CSV 文件，便于离线查看。按 `Ctrl+C` 结束记录。

## 工程目录

| 路径 | 用途 |
| --- | --- |
| [main.py](project01/main.py) | 图形模式和无窗口模式的启动入口 |
| [model.xml](project01/model.xml) · [meshes](project01/meshes/) | 仿真场景与 51 个网格资源 |
| [mujoco_sim.py](project01/mujoco_sim.py) · [aero.py](project01/aero.py) | 面板、物理仿真与内置被动气动力 |
| [sensor_output.py](project01/sensor_output.py) · [sensor_v2.py](project01/sensor_v2.py) | 传感器输出与 V2 通信协议 |
| [record_truth.py](project01/record_truth.py) | 只读状态记录工具 |
| [headless.py](project01/headless.py) | 无窗口批量运行，需支持 V2 协议的外部客户端 |

仿真使用理想化的力和力矩输入，结果仅适用于本模型。

[运行检查与常见问题](docs/VALIDATION.md) · [模型与动图来源](docs/ASSETS.md)

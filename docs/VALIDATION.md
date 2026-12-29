# v4.4 运行检查

## 命中判据

[首页动图](../运行效果图.gif)取自 v4.0 与 v4.4 联合运行的一个随机移动靶回合。仿真端按帧与控制端握手。仿真时间 **1.3070 s** 时，碰撞检测首次记录到 `dart_collision` 与 `dart_target_collision_1` 接触。

命中由仿真端碰撞检测判定。画面中的重叠、图像中是否检出绿色标记、控制端是否发令，都不能单独判定命中。此例仅展示一次闭环运行，无法估计总体命中率或证明某个控制器更优。

## 重跑同一场景

按照[首页](../README.md)分别配置两个工程。关闭其他演示实例，在控制端根目录运行以下命令。

```powershell
.\.venv\Scripts\python.exe demo.py "..\RoboMaster-Mujoco-Simulation-4.0"
```

演示程序使用仿真目录下的 `.venv` 和当前控制端的解释器。如果仿真端使用别的环境，可以追加 `--sim-python` 和该环境中 Python 可执行文件的完整路径。演示使用本机 UDP 20040～20042，单独启动图形模式使用默认端口 18980～18982。

演示从 [v4.0 的仿真初值表](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/blob/v4.0/natural_hit_table.json) 选取 21.0 m/s、19.537621° 这一行，使用随机移动靶和仿真端默认种子。控制端使用 v4.4 默认配置及 NumPy 图像处理。该选择只影响演示场景，直接运行 `active.py` 时由配套仿真端决定初始条件。

每次演示创建一个新的 `runs/demo_*/` 目录，终端会打印完整位置。

| 文件 | 查看内容 |
| --- | --- |
| `sim/summary.csv` | `hit` 为本回合结果，命中时 `contact_time_s` 为首次接触时间 |
| `sim/truth/episode_001.csv` | 仿真端逐帧记录的状态与实际施加的 `active_*` 输入 |
| `client/schema.json` | 控制器版本、算法和本回合生效的增广增益 |
| `client/tick_audit_v1.jsonl` | 每个控制拍的状态、实际执行分支与发送指令 |
| `sim.log` · `client.log` | 仿真端与控制端的启动、运行及退出信息 |

### 如何核对 APN 分支与增广项

首先查看 `client/schema.json`。演示回合的 `version` 为 `4.4`，`algorithm` 为 `apn`，`effective_controller_config.apn_target_accel_gain` 为 `0.0`。这个增益使增广项在本回合中为零。

再查看逐拍记录。本回合有 40 帧机载图像、14 个控制拍。6 拍为 `zero_command`，8 拍为 `law_executed`。这 8 拍的 `low_speed_pp_fallback` 均为 `false`，执行拍号为 4～8 和 10～12（从 0 起算）。与 v4.3 的同场景记录逐项对照，14 拍发送指令和 40 帧仿真真值均一致。该结果只适用于本次对照。

使用 v4.0 无窗口模式的默认初值另跑一回合时，10 个执行拍都进入了低速纯追踪回退。两次运行选择的控制端都是 v4.4。核对分支时请同时查看 `action_source` 和 `low_speed_pp_fallback`。回退时 `laws_v2.csv` 仍可记录增广比例导引的候选输出。查看最终发令请读 `sent_wrench`，实际施加的输入以仿真端的 `active_*` 字段为准。

未命中属于正常的实验结果。若出现进程错误、记录不完整或握手超时回退，请检查日志。

图形模式适合实时观察，目标初始条件和通信时序可能与无窗口演示不同。环境中如果额外安装了 OpenCV，图像处理路径也可能变化。请以本次运行的记录为准。

## 自动化检查

在控制端根目录执行以下命令。测试使用本地样例，不需要启动 MuJoCo。

```powershell
.\.venv\Scripts\python.exe -m pip install -r requirements-dev.txt
.\.venv\Scripts\python.exe -m pip check
.\.venv\Scripts\python.exe active.py --list-versions
.\.venv\Scripts\python.exe -m pytest -q
```

版本列表应只显示 `v4.4` 和 `apn`。测试覆盖单版本入口、图像检测、视觉惯性状态、协议、仿真时钟、记录和演示结果读取。

## 常见问题

| 现象 | 检查方式 |
| --- | --- |
| 找不到仿真目录 | 参数应指向解压后直接包含 `main.py` 和 `model.xml` 的那一级目录。路径含空格时加引号。 |
| 无窗口演示未就绪 | 检查仿真端依赖、OpenGL 驱动和 `sim.log`，确认没有其他实例占用演示端口。 |
| 运行 `active.py` 后没有窗口 | 控制端在终端运行。先启动仿真端 `main.py`，待控制端启动后在面板点击「运行 Run」。 |
| 控制端提示 UDP 无响应 | 确认两端都在本机且仿真端仍在运行。只保留一个连接该仿真的控制端。 |
| 首帧未检出目标 | 单帧状态只代表当时的观测。可结合 `logs/` 中的 `telemetry.csv` 查看后续控制拍。 |

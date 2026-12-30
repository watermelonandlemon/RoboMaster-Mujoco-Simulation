# v4.8 运行检查

## 依次运行五种预设

按照[首页](../README.md#快速开始)分别安装两个工程的依赖。关闭其他演示实例，在控制端根目录打开 PowerShell，按顺序运行五个无窗口回合。

```powershell
$sim = "..\RoboMaster-Mujoco-Simulation-4.0"
foreach ($profileName in @("lazy", "robust", "accuracy", "terminal", "peak")) {
    .\.venv\Scripts\python.exe demo.py $sim --profile $profileName
    if ($LASTEXITCODE -ne 0) { throw "演示运行异常 $profileName" }
}
```

演示程序使用仿真目录下的 `.venv` 和当前控制端的解释器。如果仿真端使用别的环境，可以追加 `--sim-python` 和该环境中 Python 可执行文件的完整路径。演示使用本机 UDP 20040～20042，单独启动图形模式使用默认端口 18980～18982。

两种入口都支持 `--profile`。`demo.py` 同时启动两端，`active.py` 仅启动控制端。两者省略预设时使用 `lazy`。`active.py` 也兼容 `--set ensemble_profile=robust`。如果两个参数指定不同名称，程序会报错退出。显式的其他 `--set` 参数优先于预设值。

## 同一场景的运行记录

演示使用 [v4.0 仿真初值表](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/blob/v4.0/natural_hit_table.json) 中的 21.0 m/s、19.537621°。移动靶种子为 `20261215`，五次运行均使用 NumPy 图像处理和逐帧握手。换一条移动靶轨迹可追加 `--seed 0`。启动种子保存在 `sim/config.json` 的 `target_seed` 中，`sim/summary.csv` 的 `episode_seed` 是派生的回合种子。

| 预设 | 图像帧 | 控制拍 | 执行综合制导 | 零指令分支 | 命中 | 首次接触 |
| --- | ---: | ---: | ---: | ---: | --- | ---: |
| `lazy` | 40 | 14 | 7 | 7 | 是 | 1.3118 s |
| `robust` | 40 | 14 | 8 | 6 | 是 | 1.3152 s |
| `accuracy` | 40 | 14 | 8 | 6 | 是 | 1.3138 s |
| `terminal` | 40 | 14 | 7 | 7 | 是 | 1.3136 s |
| `peak` | 40 | 14 | 6 | 8 | 是 | 1.3212 s |

命中由 MuJoCo 首次检测到 `dart_collision` 和 `dart_target_collision_1` 接触判定。表中两种分支对应本次逐拍记录的 `law_executed` 和 `zero_command`。执行控制律的次数与发送非零指令的次数应分别统计。以上五次运行只覆盖一个场景，无法证明某一预设普遍更优。

## 检查实际生效的预设

每次演示创建一个新的 `runs/demo_*/` 目录，终端会打印完整位置。

| 文件 | 查看内容 |
| --- | --- |
| `sim/summary.csv` | `hit` 为本回合结果，命中时 `contact_time_s` 为首次接触时间 |
| `sim/truth/episode_001.csv` | 仿真端逐帧记录的状态与实际施加的 `active_*` 输入 |
| `client/schema.json` | 控制器版本、算法和本回合生效的配置 |
| `client/tick_audit_v1.jsonl` | 每个控制拍的状态、实际执行分支与发送指令 |
| `sim.log` · `client.log` | 仿真端与控制端的启动、运行及退出信息 |

在 `client/schema.json` 中核对 `version` 为 `4.8`、`algorithm` 为 `ensemble`。`effective_controller_config.ensemble_profile` 给出预设名，`ensemble_weights` 给出实际使用的七项权重。演示程序还会逐项检查所选预设的参数。图形模式请查看控制端 `logs/` 下本次启动生成的 `config.json`。

`client/laws_v2.csv` 中的 21 列候选值分别来自七种基础方法。查最终发令请读逐拍记录中的 `sent_wrench`，查仿真实际输入请读真值文件中的 `active_*`。

未命中属于正常的实验结果。若出现进程错误、记录不完整或握手超时回退，请检查日志。

图形模式适合实时观察，目标初始条件和通信时序可能与无窗口演示不同。环境中如果额外安装了 OpenCV，图像处理路径也可能变化。请以本次运行的记录为准。

## 自动化检查

在控制端根目录执行以下命令。测试使用本地样例，不需要启动 MuJoCo。

```powershell
.\.venv\Scripts\python.exe -m pip install -r requirements-dev.txt
.\.venv\Scripts\python.exe -m pip check
.\.venv\Scripts\python.exe active.py --list-versions
.\.venv\Scripts\python.exe active.py --list-profiles
.\.venv\Scripts\python.exe -m pytest -q
```

版本列表应显示 `v4.8` 和 `ensemble`。预设列表应包含上表五个名称。测试覆盖预设选择、参数覆盖、配置记录、图像检测、状态估计、通信协议、时钟、逐拍日志和演示结果核对。

## 常见问题

| 现象 | 检查方式 |
| --- | --- |
| 找不到仿真目录 | 参数应指向解压后直接包含 `main.py` 和 `model.xml` 的那一级目录。路径含空格时加引号。 |
| 无窗口演示未就绪 | 检查仿真端依赖、OpenGL 驱动和 `sim.log`，确认没有其他实例占用演示端口。 |
| 运行 `active.py` 后没有窗口 | 控制端在终端运行。先启动仿真端 `main.py`，待控制端启动后在面板点击「运行 Run」。 |
| 控制端提示 UDP 无响应 | 确认两端都在本机且仿真端仍在运行。只保留一个连接该仿真的控制端。 |
| 首帧未检出目标 | 单帧状态只代表当时的观测。可结合 `logs/` 中的 `telemetry.csv` 查看后续控制拍。 |

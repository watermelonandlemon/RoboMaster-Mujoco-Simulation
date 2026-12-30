# v4.9 运行检查

## 重跑同一场景

按[首页](../README.md#快速开始)安装两个工程的依赖，在控制端根目录打开 PowerShell。对照时只改变运行模式。

```powershell
$sim = "..\RoboMaster-Mujoco-Simulation-4.0"
.\.venv\Scripts\python.exe demo.py $sim
.\.venv\Scripts\python.exe demo.py $sim --mode model --model mlp_512
```

演示默认使用仿真端目录下的 `.venv`。其他环境请在命令末尾添加 `--sim-python` 和仿真端 Python 可执行文件的完整路径。默认移动靶种子为 `20261215`，可用 `--seed` 指定其他种子。图形模式的初值和消息时序可能不同。

两次演示使用同一版 v4.0 仿真端、相同的随机移动靶设置和逐帧握手。图像处理使用 NumPy。命中以 MuJoCo 检测到 `dart_collision` 和 `dart_target_collision_1` 接触为准。

| 本次记录 | 默认混合 | MLP-512 单模型 |
| --- | ---: | ---: |
| 机载图像 | 40 帧 | 63 帧 |
| 控制拍 | 14 | 21 |
| 模型加载状态 | `not_loaded` | `loaded` |
| 实际调用 / 有效输出 | 0 / 0 | 7 / 7 |
| 主要分支 | 7 拍专家接管 | 7 拍单模型 |
| 回合结束 | 1.3118 s | 2.1000 s |
| 仿真结果 | 命中 | 未命中 |

## 检查模型调用

每次演示会打印本次的 `runs/demo_*/` 目录。可以按以下顺序核对。

| 文件 | 查看内容 |
| --- | --- |
| `client/schema.json` | `version` 为 `4.9`，`algorithm` 为 `neuro`。在 `effective_controller_config.neuro_policy_file` 查看请求的文件名。 |
| `client/finish_v3.json` | `policy_identity` 下的 `status`、`predict_calls`、`valid_outputs` 记录实际加载和调用情况。加载成功后，`load.sha256` 给出该文件的完整哈希。 |
| `client/tick_audit_v1.jsonl` | 逐拍查看 `predict_called`、`output_valid`、实际执行分支 `action_source` 以及最终发送的 `sent_wrench`。 |
| `sim/truth/episode_001.csv` | `active_*` 记录仿真端实际施加的主动输入。 |
| `sim/summary.csv` | `hit` 为回合结果。命中时 `contact_time_s` 为首次接触时间。 |

**调用统计只看当拍记录。** `features_v2.csv` 的旧字段 `network_called` 表示存在缓存，未执行新推理时也可能为 1。某一拍即便调用了模型，最终动作也可能由专家决定。混合模式下从未进入推理分支时，`not_loaded` 是正常的回合结果。

## 单模型运行记录

下面每行是上述同一演示场景中的一次单模型运行。所有模型都通过了实际加载、文件哈希和有限输出检查。表格用于验证模型接口和演示复现，不能用一个场景估计命中率或比较模型优劣。

| 模型 | 控制拍 | 实际调用 | 有效输出 | 仿真结果 |
| --- | ---: | ---: | ---: | --- |
| `mlp_512` | 21 | 7 | 7 | 未命中 |
| `mlp_256` | 21 | 7 | 7 | 未命中 |
| `mlp_128` | 21 | 7 | 7 | 未命中 |
| `mlp_64` | 21 | 7 | 7 | 未命中 |
| `mlp_l` | 21 | 7 | 7 | 未命中 |
| `mlp_m` | 21 | 7 | 7 | 未命中 |
| `mlp_s` | 21 | 7 | 7 | 未命中 |
| `legacy48` | 21 | 7 | 7 | 未命中 |
| `tcn_s` | 21 | 7 | 7 | 未命中 |
| `tcn_m` | 21 | 7 | 7 | 未命中 |
| `tcn_l` | 21 | 7 | 7 | 未命中 |
| `lnn_s` | 21 | 7 | 7 | 未命中 |
| `lnn_m` | 21 | 7 | 7 | 未命中 |
| `lnn_l` | 21 | 7 | 7 | 未命中 |
| `linear` | 21 | 7 | 7 | 未命中 |
| `knn` | 21 | 9 | 9 | 未命中 |
| `rbf` | 14 | 9 | 9 | 命中，1.3242 s |

若要复查整张表，请在同一窗口依次运行各模型。模型文件位置见[模型目录](../models/README.md)。

```powershell
$names = @(
    "mlp_512", "mlp_256", "mlp_128", "mlp_64", "mlp_l", "mlp_m", "mlp_s", "legacy48",
    "tcn_s", "tcn_m", "tcn_l", "lnn_s", "lnn_m", "lnn_l", "linear", "knn", "rbf"
)
foreach ($name in $names) {
    .\.venv\Scripts\python.exe demo.py $sim --mode model --model $name
    if ($LASTEXITCODE -ne 0) { throw "演示运行异常 $name" }
}
```

`MISS` 表示仿真正常结束且没有记录到目标接触。程序异常退出、模型文件不一致或握手超时需要另查 `client.log` 和 `sim.log`。

## 自动化检查

在控制端根目录执行以下命令。测试包含随包模型读取、前向推理、状态重置、事件记录和演示核验，无需启动仿真端。

```powershell
.\.venv\Scripts\python.exe -m pip install -r requirements-dev.txt
.\.venv\Scripts\python.exe -m pip check
.\.venv\Scripts\python.exe active.py --list-versions
.\.venv\Scripts\python.exe active.py --list-models
.\.venv\Scripts\python.exe -m pytest -q
```

## 常见问题

| 现象 | 检查方式 |
| --- | --- |
| 找不到仿真目录 | 参数应指向解压后直接包含 `main.py` 和 `model.xml` 的那一级目录。路径含空格时加引号。 |
| 无窗口演示未就绪 | 检查仿真端依赖、OpenGL 驱动和 `sim.log`，确认没有其他实例占用演示端口。 |
| 运行 `active.py` 后没有窗口 | 控制端在终端运行。先启动仿真端 `main.py`，待控制端启动后在面板点击「运行 Run」。 |
| 控制端提示 UDP 无响应 | 确认两端都在本机且仿真端仍在运行。只保留一个连接该仿真的控制端。 |
| 首帧未检出目标 | 单帧状态只代表当时的观测。可结合 `logs/` 中的 `telemetry.csv` 查看后续控制拍。 |

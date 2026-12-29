# v4.0 运行检查

## 自动化检查

按[项目首页](../README.md)建立环境，在仓库根目录运行以下命令。

```powershell
.\.venv\Scripts\python.exe -m pip install -r requirements-dev.txt
.\.venv\Scripts\python.exe -m pip check
.\.venv\Scripts\python.exe project01\main.py --help
.\.venv\Scripts\python.exe -m pytest -q
```

[场景加载测试](../tests/test_distribution.py)检查相机、51 个网格、中文路径以及工作目录变化。[仿真端测试](../project01/tests/)覆盖回合时钟、控制输入缓存和重置。自动化检查不要求启动外部控制端。

## 手动检查

1. 运行 `project01/main.py`。确认场景能显示，控制面板初始暂停。
2. 启动 `project01/record_truth.py`，在面板点击「运行 Run」，随后暂停并重置。
3. 在记录器窗口按 `Ctrl+C`，检查 `var/truth/` 中的 CSV 文件与数据行。

## 常见问题

| 现象 | 检查方式 |
| --- | --- |
| 无法识别 `py` | 使用本机的 Python 3.12 可执行文件创建环境，确保安装与运行使用同一个解释器。 |
| 窗口或相机渲染失败 | 检查 Tk 和 OpenGL 驱动。无窗口模式也需要图形环境支持离屏渲染。 |
| 模型加载失败 | 保留 `project01/model.xml` 与 `project01/meshes/` 的目录结构，检查网格文件是否齐全。 |
| 端口被占用 | 检查本机 UDP 18980、18981、18982 是否已有仿真进程在使用。 |
| 无窗口模式等待订阅后退出 | `--headless` 需要指定一个尚不存在的输出目录，启动后 15 秒内要有 V2 客户端订阅图像并参与逐帧握手。只订阅状态的记录器无法满足此条件。单独体验仿真请直接运行图形模式。 |

## 数据含义

`dart/state` 是仿真状态，`dart/image` 和 `dart/imu` 是传感器数据。使用测量数据时，请区分仿真状态和含有噪声、偏差的观测，并查看对应的坐标系与单位。开启 `--ideal-sensors` 可以关闭 IMU 零偏、噪声和量化，`--no-aero` 可以关闭内置被动气动力。

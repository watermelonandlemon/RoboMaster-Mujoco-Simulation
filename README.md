# 版本更新说明

# v0.1

第一个工程;

导入了来自西安交大在RM社区发布的2026年非制导镖模型;

通过Mujoco软件打开,未使用python;

因未使用python,无法进行人为控制,打开后表现为飞镖的自由落体;

# v0.2

在V0.1的基础上,加入了python控制程序;

构建了控制面板,可以人为设定飞镖的发射位置、发射角度与发射初速度;

# v0.3

第一版场地文件2027rmuc.obj,是“2027rmuc.blend”导出的obj文件;

场地反向导入回Blender后显示为灰白色,即该文件不包含颜色信息;

# v0.4

在v0.3的基础上,将2027rmuc.obj减面后得到part_00.obj;

用python调用Mujoco显示该场地模型;

场地模型无颜色信息;

# v0.5

在v0.1和v0.4的基础上,把飞镖和场地放到一起;

用python调用Mujoco显示场地模型+飞镖模型;

场地模型无颜色信息;

# v0.6

在v0.5的基础上,重新导出了场地模型obj文件,具备了颜色信息;

# v0.7

在v0.6的基础上,添加了飞镖镖头的视觉视角("["键进入,ESC键退出),让运行时的自由视角初始化为场地正中央;

# v0.8

在v0.7的基础上,增加了飞镖的运动功能,并增加了速度设定面板,但RM场地仍为不可碰撞;

# v0.9

在v0.8的基础上,精简了代码,并把发射角度加入到面板之中;

# v1.0

在v0.9的基础上,做的场地模块查看器,得出"无法用现有场地模型进行碰撞仿真"的结论;

# v1.1

在v0.9的基础上,添加两块板状碰撞箱,分别位于基地与前哨站的飞镖靶上,并隐藏;

# v1.2

在v1.1的基础上,第一个能完整运行的工程;

# v1.3

在v1.2的基础上,提高了绿灯的亮度,增加了飞镖与目标的距离曲线;

# v1.4

沿用v1.3的代码,地图模型重新分割、减面(总三角面数由原版的707万减少至337万)导入,将基站镖靶与地图其他部分分开,便于后续制作移动靶;

# v1.5

在v1.4的基础上,地图模型继续减面,总三角数降至165万,此后沿用该地图模型;


# v1.6

在v1.5的基础上,地图模型继续减面,总三角数降至143万;

# v1.7

在v1.5的基础上,在面板上增加了基站镖靶的移动控制滑块,并对面板上的布局与冗余文字进行了整理,更改了初始自由视角为正对基地镖靶;

# v1.8

在v1.7的基础上,添加了固定目标、固定目标、随机移动、末端移动的功能;

# v1.9

在v1.8的基础上,增加了飞镖的12变量监视,美化了控制面板;

# v2.0

在v1.9的基础上,增加了1输出接口与2输入接口;

# v2.1

在v2.0的基础上,修改了接口的接入方式,模仿ROS2;

# v2.2

在 v2.1 的基础上，将传感器输出拆分为状态、IMU、图像三个独立话题，并完善 Project02，新增基于实时速度与姿态的飞镖气动阻力及力矩计算。

# v2.3

新增[视觉真值话题](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v2.3) `dart/vision_gt`，提供基地绿灯的像素坐标和可见性。

# v2.4

[清理冗余代码](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v2.4)，保留原有功能。

# v2.5

新增[十字标记](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v2.5)，无需渲染机载图像即可显示绿灯位置。

# v3.0

独立发布[仿真端](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v3.0)（`project01`），可搭配 v3.1 至 v3.7 的任一控制端（`project02`）进行真值闭环仿真。

# v3.1

采用[纯追踪](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v3.1)（PP），追踪靶心的当前位置。

# v3.2

采用[前置追踪](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v3.2)（Lead Pursuit），预测飞镖到达时的靶心位置。

# v3.3

采用[比例导引](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v3.3)（PN），根据视线角速度和接近速度修正航向。

# v3.4

采用[增广比例导引](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v3.4)（APN），在比例导引的基础上引入靶标加速度估计。

# v3.5

采用[零控脱靶量制导](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v3.5)（ZEM），预测停止主动修正后飞镖与靶心的偏差。

# v3.6

采用[模型预测控制](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v3.6)（MPC），滚动预测飞行轨迹，权衡末端偏差与控制代价。

# v3.7

采用[滑模制导](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v3.7)（SMG），减小垂直于视线的相对速度分量。

# v4.0

相比 v3.0，[仿真端](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v4.0)内置被动气动力，新增 IMU 误差模拟、无窗口批量仿真和自动命中判定，可搭配 v4.1 至 v4.7 的任一控制端。

# v4.1

相比 v3.1，[纯追踪](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v4.1)（PP）改用机载图像、IMU 和发射初值估计相对运动，默认开启姿态辅助。

# v4.2

相比 v3.2，[前置追踪](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v4.2)（Lead Pursuit）根据视觉惯性估计的靶速，动态调整纯追踪与前置追踪的权重。

# v4.3

相比 v3.3，[比例导引](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v4.3)（PN）改用图像和 IMU 估计视线角速度，估计初速较低时回退到纯追踪。

# v4.4

相比 v3.4，[增广比例导引](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v4.4)（APN）改用视觉惯性数据估计靶标加速度，增广项默认关闭。

# v4.5

相比 v3.5，[零控脱靶量制导](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v4.5)（ZEM）结合视觉、IMU 和上一拍指令，预测飞镖最接近靶心时的偏差。

# v4.6

相比 v3.6，[模型预测控制](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v4.6)（MPC）改用视觉惯性估计的运动状态，并调整了末端速度和控制代价的权重。

# v4.7

相比 v3.7，[滑模制导](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v4.7)（SMG）改用视觉惯性估计的当前视线，取消了依赖已知轨道边界的折返预测。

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

# v2.3～v2.5

| 版本 | 更新内容 |
| --- | --- |
| [v2.3](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v2.3) | 新增视觉真值话题 `dart/vision_gt`，提供基地绿灯的像素坐标和可见性 |
| [v2.4](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v2.4) | 精简冗余代码，功能不变 |
| [v2.5](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v2.5) | 用十字标记显示绿灯位置，无需渲染机载图像 |

# v3.0～v3.7

[v3.0](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v3.0) 是独立仿真端（`project01`），可搭配下列任一控制端（`project02`）。七种算法均使用仿真真值。

| 版本 | 控制算法 | 主要区别 |
| --- | --- | --- |
| [v3.1](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v3.1) | 纯追踪（PP） | 追踪靶心当前位置 |
| [v3.2](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v3.2) | 前置追踪（Lead Pursuit） | 预测飞镖到达时的靶心位置 |
| [v3.3](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v3.3) | 比例导引（PN） | 根据视线转动快慢和接近速度修正航向 |
| [v3.4](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v3.4) | 增广比例导引（APN） | 在 PN 基础上考虑靶标加速度 |
| [v3.5](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v3.5) | 零控脱靶量制导（ZEM） | 预测停止主动修正后的脱靶量 |
| [v3.6](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v3.6) | 模型预测控制（MPC） | 滚动预测，权衡末端偏差与控制代价 |
| [v3.7](https://github.com/watermelonandlemon/RoboMaster-Mujoco-Simulation/tree/v3.7) | 滑模制导（SMG） | 减小垂直于视线的相对速度分量 |

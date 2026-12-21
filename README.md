# Ackermann Autonomy

面向阿克曼转向小车的室内自主导航工程。仓库涵盖 3030 底盘建模、MuJoCo 视觉导航实验、ROS 2 / Gazebo 导航、实车驱动以及激光雷达与相机标定。

**截至 2026-12-21**，ProcTHOR 公寓的五房间、厨房两条路线分别跑了正常配置和两个扰动种子。6 次均到达，累计 144.29 m，非地面接触 0 次，对原目标最大停车误差 9.21 cm。在线跟踪使用后轮编码器和雷达地图定位，仍依赖离线地图、已知起点和路线监督。

**[低速迁移附加试验](docs/experiments/lightnav_transfer.md#附加批次的制动补偿结果)**　在重规划时预留转向修正余量，制动计算增加 80 ms 执行延迟。扰动种子 17 下实驶 20.28 m 和 34.33 m，距原目标分别为 6.27 cm 和 0.58 cm。默认底盘驱动离线回放 11,336 条指令，转角限幅 0 次。[复现方式](hardware/chassis-cad/procthor_val2/README.md#预留转向余量)

**实车暂未放行。** 独立箱体测试中，现有 23° 雷达漏检了起步时距车身中心 0.9 m 的 10 cm 高箱体，发生碰撞。底盘驱动默认几何参数也与仿真不一致。当前结果支持继续离线和隔离台架验证。

[迁移日志及失败案例](docs/experiments/lightnav_transfer.md) · [六次运行指标](docs/results/procthor_val2/20261221/transfer.json) · [复现实验](hardware/chassis-cad/procthor_val2/README.md#长程迁移回归) · [运行 Gazebo](docs/gazebo_quickstart.md) · [交接记录](docs/project_handoff.md)

下图来自[较早的实时基线](docs/results/procthor_val2/20261221/metrics.json)，当时控制器直接使用仿真位姿。

![公寓终点实测画面。右上角为参考路线与实驶轨迹，左下角为速度和加速度，右下角为模拟雷达点云](docs/results/procthor_val2/20261221/frame.jpg)

## 当前进展

| 方向 | 已验证的结果 | 尚待验证 | 入口 |
| --- | --- | --- | --- |
| 底盘与传感器模型 | 3030 底盘 CAD、MuJoCo 关节模型、Habitat 资产及 23° 传感器支架 | 实车轮胎接触参数、转向端点及车体到 IMU 的变换 | [底盘视图](hardware/chassis-cad/output/chassis_views.png) · [Habitat 资产](hardware/chassis-cad/habitat_export/README.md) |
| MuJoCo 与 LightNav | 路线监督下通过双路线回归，完成时序轨迹拟合、雷达定位和物理重放 | 消除起步盲区，量化无路线接管时的成功率 | [实验说明](hardware/chassis-cad/procthor_val2/README.md) |
| Gazebo 与 Nav2 | 100 m² 场景完成二维建图、保存、AMCL 重定位和人工命名目标导航 | 固定目标回归 21 次成功 20 次，仍需连续稳定性验证 | [建图实验](docs/experiments/indoor_navigation_baseline.md) · [回归记录](docs/experiments/multisensor_m0_m1.md) |
| 实车底盘 | Jetson 完成接口预检，树莓派 4B 架空台架完成双轮启停、调速和失能 | CAN 稳定性、轮向、舵机标定、负载及急停验收 | [驱动](src/ackermann_hardware/README.md) · [调试台](tools/chassis-panel/README.md) |
| MID-360S 与 Gemini Pro | 独立工作区完成标定结果复核、FAST-LIO2 与着色模块构建，3 项着色测试通过 | 接入底盘前核对时间基准、外参和 TF 发布权，验证三维闭环精度 | [标定与建图](hardware/livox-gemini/README.md) · [验证范围](hardware/livox-gemini/CHANGELOG.md) |

## 公寓实验如何工作

[规划脚本](hardware/chassis-cad/procthor_val2/build_route.py)读取已知场景的碰撞几何，用 8 cm 栅格、48 个航向和 5 种前进曲率搜索可行路径。终点取距起点最远的可达位置。保存的[参考路线](hardware/chassis-cad/procthor_val2/reference_route.json)包含 517 个位置与航向样点，全长 25.13 m，未预设速度。

1. **视觉输入**　仿真用车身位姿把前方第 18 个路线样点转换成局部方向和距离。LightNav-0.5 接收这条文字提示、Gemini RGB 历史帧和车辆参数。
2. **轨迹选择**　模型输出 10 个相对航点，每点包含前向位移、左向位移和航向角，间隔 0.1 s。控制器将延迟返回的预测变换到当前车身坐标系，默认选取与路线曲率相容的前进点。迁移试验开启 `--horizon`，按 0.25 m/s 上限重定时，对可用的多个航点拟合后轴弧线，弯道降速。
3. **执行与保护**　后轴跟踪器以 50 Hz 更新目标，MuJoCo 以 500 Hz 推进。默认用场景碰撞几何预检前进弧。启用 `--lidar-guard` 后，控制器根据模拟点云限速和停车。两种模式都检查实际物理接触，点云均不输入 LightNav。默认遇到模型停车信号结束运行，显式启用 `--route-supervised` 后才允许已知路线在预检通过时接管。

LightNav 已通过 `embodiment` 接收阿克曼底盘描述。实时模式另可用 `--vehicle-hint` 补充轴距、最小转弯半径和前进限制。固定画面下，追加提示改变了 12 组中的 4 组动作编码，仍有 5 组返回旋转标记。执行前继续检查曲率。[参数说明与验证方法](hardware/chassis-cad/procthor_val2/README.md#vehicle-input)

### 实时基线与推理延迟

记录对应提交 `37d4561` 的实时控制逻辑，场景为 ProcTHOR `val_2`。计时从首次预测返回开始，排除加载与暂停时间。

| 指标 | 实测值 |
| --- | --- |
| 仿真时间 / 实际耗时 | 103.800 s / 103.803 s |
| 参考长度 / 实驶距离 / 终点误差 | 25.134 m / 25.224 m / 0.01035 m |
| 窗口更新 / 点云刷新 | 29.99 FPS / 9.42 Hz |
| 模型返回频率 / 采集至接收延迟中位数 | 0.87 Hz / 1.10 s |
| 50 ms 速率差分的切向加速度绝对峰值 | 0.248 m/s² |
| [物理重放](docs/results/procthor_val2/20261221/verification.txt) | 51,900 步，采样关节位置最大误差 0，非地面接触 0 次 |

90 轮中，**11 轮融合模型预测，70 轮使用路线恢复，9 轮在模型报告停车后由路线接管**。采集至接收的延迟中位数已超过约 1 s 的预测时域。显示帧率、图像采样频率和模型返回频率需要分别衡量。仓库中的[第 52 轮停车样例](hardware/chassis-cad/procthor_val2/example/rounds.jsonl)保留用于对照。

随后测试了两组短历史配置。8 帧模式达到 **1.33 Hz**，中位延迟 **0.70 s**。4 帧配合可选加速库达到 **1.73 Hz**，中位延迟 **0.54 s**。排除起步首轮后，两组均无超过 1 s 的回复。短历史会丢失较早的视觉线索，因此保留为可选实验参数。详见[对照数据](docs/results/procthor_val2/20261221/inference.json)与[复现方法](hardware/chassis-cad/procthor_val2/README.md#lightnav-latency)。

## 选择运行环境

### MuJoCo 公寓实验

使用 MuJoCo 3.4.0、NumPy、SciPy、Pillow 和 Noto Sans CJK 字体。实时窗口使用 Linux GTK 3。场景资产、LightNav 源码与 VLNCE 权重需另行准备。下面的命令从仓库根目录执行，使用已配置的仿真 Python 环境。

```bash
cd hardware/chassis-cad/procthor_val2
python -m unittest test_tracking test_realtime
```

[公寓运行指南](hardware/chassis-cad/procthor_val2/README.md)提供上游版本、场景生成、推理进程、实时窗口、无界面运行和日志校验步骤。仅查看结果可直接打开[终点画面](docs/results/procthor_val2/20261221/frame.jpg)或[参考路线图](hardware/chassis-cad/procthor_val2/reference_route.png)。

### ROS 2 与 Gazebo

目标平台为 Ubuntu 24.04、ROS 2 Jazzy 和 Gazebo Harmonic。以下 Bash 命令从仓库根目录执行。仅构建 `src/`，避免混入独立的传感器工作区。

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --base-paths src --symlink-install
source install/local_setup.bash
ros2 launch ackermann_simulation sim.launch.py line_speed:=0.10
```

默认启动视觉循迹。结束该场景后，可单独运行以下导航示例。

```bash
ros2 launch ackermann_simulation nav2_waypoint_nav.launch.py \
  send_waypoints:=true use_rviz:=true use_rqt_plots:=true
```

在这个 Nav2 示例中，模拟雷达点云进入 VoxelLayer，并投影为 `/scan_nav` 供 Collision Monitor 使用。MuJoCo 公寓实验使用独立的感知与控制代码。

[仿真参数、话题与车型替换](docs/gazebo_quickstart.md) · [轨迹跟踪与避障](docs/waypoint_obstacle_avoidance.md) · [室内语义导航](docs/indoor_semantic_navigation.md) · [感知测试](docs/perception_navigation.md)

### 实车与独立传感器工作区

实车先阅读 [Jetson 接线与台架准备](docs/jetson_hardware_setup.md)和[底盘驱动说明](src/ackermann_hardware/README.md)。树莓派 CANopen 与 Jetson 厂商协议的参数不同。首次上电保持电机失能，先做架空台架验证，手动调试台与自动控制进程分开运行。

实车控制链为 `Nav2 → velocity_smoother → Collision Monitor → /cmd_vel_safe → twist_to_ackermann → /drive → 底盘驱动器`。ROS 导航只使用估计位姿，`/tf_ground_truth` 仅供仿真评估。详见 [Sim2Real 验收计划](docs/sim2real_plan.md)。

`hardware/livox-gemini/` 是独立 ROS 2 工作区。按[环境恢复说明](hardware/livox-gemini/docs/build.md)单独构建。标定参数对应记录中的设备和安装方式，换机后需要复核。[移动彩色建图与高斯预览](hardware/livox-gemini/docs/pipeline.md)列出了所需的外部工具和数据。

## 代码导航

| 路径 | 职责 |
| --- | --- |
| [src/ackermann_description](src/ackermann_description) | 车体与传感器描述、TF 几何 |
| [src/ackermann_autonomy](src/ackermann_autonomy) | 控制适配、导航、语义目标、视觉与诊断 |
| [src/ackermann_hardware](src/ackermann_hardware) | 实车 CAN、PWM、轮速反馈和里程计 |
| [src/ackermann_bringup](src/ackermann_bringup) | 平台控制接口与实机启动 |
| [src/ackermann_simulation](src/ackermann_simulation) | Gazebo 场景、桥接、地图、RViz 和回归测试 |
| [hardware/chassis-cad](hardware/chassis-cad) | CAD、MuJoCo、Habitat 和 LightNav 实验 |
| [hardware/livox-gemini](hardware/livox-gemini) | 外参、时间同步、FAST-LIO2 和着色工具 |

[包依赖与职责](docs/architecture.md) · [多传感器融合计划](docs/multisensor_fusion_plan.md) · [当前进展与已知限制](docs/project_handoff.md)

## 下一步

1. 在多条路线中分别验证历史长度与推理加速的效果，比较延迟、模型选点比例和终点误差。
2. 实测车身尺寸、转角端点、制动距离和雷达盲区，复核支架与补盲方案。
3. 在新场景对比纯路线跟踪、路线监督和无路线接管三种模式。

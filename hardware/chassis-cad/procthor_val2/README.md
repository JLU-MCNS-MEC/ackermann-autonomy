# 3030 阿克曼小车公寓测试与行驶诊断

[保存的停车现场](example/dashboard.jpg) 同时显示车外视角、Gemini RGB、房间俯视图、车身局部图、点云、执行目标和运动曲线。绿点表示模型的 10 个原始预测，黄点表示控制器的执行目标。航点以米、弧度表示，坐标顺序为前、左、航向。地图上方为 MuJoCo 世界 +Y。

![停车现场](example/dashboard.jpg)

## 已记录的结果

参考路线全长 25.13 m，从世界坐标 (8.20, 13.60) 出发，经过 5 个房间，终点为 (2.80, 2.22)。沿参考路线检查了 517 个姿态。示例保存的是一次在第 52 轮停止的闭环实验，停车位置为 (11.934, 9.733) m。模型请求原地转向，控制器未找到可通行的前进目标。按原始控制重放的非地面接触计数为 0，停车时右前轮和最近门框的碰撞几何间隙为 0.259 m。

- [规划路线和朝向](reference_route.json) 与 [房间图](reference_route.png)
- [模型输出、选择理由对应的状态、目标来源和执行轨迹](example/rounds.jsonl)
- [运动遥测](example/drive_telemetry.csv)、[接触检查](example/scene_contacts.json) 和 [停车间隙](example/stop_clearance.json)

旧版示例使用原生 MuJoCo 底盘模型，物理步长为 2 ms。每轮依据 Gemini 图像和局部路线提示预测 10 个 SE(2) 航点，按转角和碰撞约束选点。原地转向意图可转换为前进弧；使用参考路线恢复时，窗口显示对应来源。驱动指令为 0.25 m/s，每段约 0.14 m 后重新规划。曲线按仿真时间显示平面速率和 50 ms 速率差分。重放日志对照逐段实测位置。

点云以 MJCF 中的 Livox 球罩中心和倾斜安装体朝向为准。每次在水平 360°、垂直 −7° 至 +52° 范围发出 2,880 条射线，显示 10 m 内的环境表面回波。颜色对应车体坐标中的高度。该图层排除本车，适用于检查墙体、家具与路线的空间关系。它不测量保护笼自遮挡，也不模拟 Livox 原机扫描时序。

## 查看已有结果

静态截图、路线、航点和遥测可以直接查看。交互回放读取已保存的关节姿态，仅做前向几何计算和渲染，无需推理权重。以下命令从本目录执行。使用 MuJoCo 3.4.0、NumPy、SciPy、Pillow，窗口进程需要 Tk，中文标签需要 Noto Sans CJK。在 Linux GPU 环境可设置 `MUJOCO_GL=egl`。

```bash
git clone https://github.com/lightorigins/LightNav-0.5.git /tmp/LightNav-0.5
git -C /tmp/LightNav-0.5 checkout 182f5b0e8e5f647dd81ef554fb2fd65c80fbbd5b
python build_route.py /tmp/LightNav-0.5 --scene-only
run=$(mktemp -d)
cp example/{rounds.jsonl,drive_telemetry.csv,drive_poses.npy,scene_contacts.json} "$run/"
python drive_dashboard.py "$run" &
python debug_window.py "$run"
```

使用滑条检查某个时刻，点击“定位停车现场”跳到末帧。左键拖动车外视角，滚轮缩放，空格切换播放。窗口可以从标题栏关闭。

## 连续跟踪与提前停车诊断（2026-12-20）

在 `971e995` 底盘上重新生成场景并运行原控制器，第 52 轮在 (11.944, 9.746) m 停车。实际走过 5.662 m，偏离参考折线 0.233 m。局部提示要求向右约 0.72 m，LightNav 输出 10 个原地左转航点。恢复候选中，前 5 个点前向距离不足，其余 20 条候选弧在 0.26–0.30 m 处预测到门框接触。原控制日志重放确认实际非地面接触为零。旧版 `example` 的严格物理重放需配套 `a341eed` 底盘。

原控制器完成每一小段都把轮速和转角清零 100 ms，再阶跃恢复到 0.25 m/s。该次实验发生 51 次清零。新控制器每 50 ms 用后轴跟踪参考路线，前视 7 个样点，每 0.6 s 获取一次视觉预测。只融合与路线曲率差不超过 0.2 m⁻¹ 的可行前进预测，模型对目标曲率的修正量最大为 0.08 m⁻¹。起步和终点减速各用 2 s 五次曲线，曲率变化率上限为 3 m⁻¹/s。推理等待期间仿真时钟暂停，实车实时性尚未验证。

默认遇到模型 `stop=true` 结束仿真。实测第 12 轮曾出现 `<pwait>` 和全零航点，接口报告停车，距目标仍有 12.04 m。静态公寓测试可显式启用 `--route-supervised` 让路线在此情况下接管。每轮检查 0.20 m 前进弧，每个物理步检查真实接触，预测受阻或检测到非地面接触仍退出。该模式依赖场景中的已知路线和 MuJoCo 位姿，不能作为纯视觉自主导航或实车安全验证。

本次路线监督模式共 169 轮，28 轮融合模型、121 轮使用路线恢复、20 轮在模型报告停车时由路线接管。仿真 103.90 s，按 50 ms 采样的实际轨迹长度 25.235 m，最大横向误差 0.0585 m，终点误差 0.00768 m，非地面接触 0 次。速度指令仅在终点归零。以 50 ms 实测速率差分计算，切向加速度从原控制器的 [−5.067, 5.041] m/s² 降至 [−0.281, 0.248] m/s²。以 2 ms 计算的实测峰值仍达 1.895 m/s²，不能把指令平滑等同于物理加速度完全连续。

## 新的闭环实验

先按上述步骤准备场景。移除 `--scene-only` 会重新规划路线并写入路线文件。LightNav 使用官方 VLNCE 检查点和 HF 后端，按官方训练范围设置解码先验为 1.52 m/s 和 3.142 rad/s，小车执行速度单独限幅。下例中的三个解释器分别指向已配置的模型推理、MuJoCo、Tk 环境。使用独立的空输出目录以保留历史记录。

```bash
run=$(mktemp -d)
mkdir "$run/ipc"
"$INFER_PYTHON" ../habitat_export/lightnav_worker.py "$LIGHTNAV_SOURCE" "$LIGHTNAV_MODEL" "$run/ipc" &
worker=$!
trap 'kill "$worker" 2>/dev/null || true' EXIT
"$SIM_PYTHON" live_apartment.py "$run" &
sim=$!
"$GUI_PYTHON" live_window.py "$run"
wait "$sim"
```

运行无界面的路线监督测试时，保留上面的推理进程，将启动仿真和窗口的三行替换为以下命令。

```bash
"$SIM_PYTHON" live_apartment.py "$run" --headless --route-supervised
"$SIM_PYTHON" diagnose_drive.py "$run"
"$SIM_PYTHON" -m unittest test_tracking
```

`rounds.jsonl` 记录每轮原始预测、参考路线索引、模型与路线融合或接管来源。`scene_contacts.json` 保存结束状态、终点误差和接触事件。`physics.npy` 各列依次为仿真秒、速度指令、曲率指令、世界系实测 vx、vy，采样间隔 2 ms。新日志重放校验关节位置、平面速度和接触数量。使用上面的交互回放命令可直接打开新输出目录，无需复制旧示例。

原场景与 THOR 资产由 Allen Institute for AI 创建，按 CC BY 4.0 发布。底盘与交互诊断代码在本仓库中，场景纹理、第三方网格和模型权重由各自来源提供。[LightNav 官方示例](https://github.com/lightorigins/LightNav-0.5/tree/182f5b0e8e5f647dd81ef554fb2fd65c80fbbd5b/mujoco_demo) · [场景资产声明](https://github.com/lightorigins/LightNav-0.5/blob/182f5b0e8e5f647dd81ef554fb2fd65c80fbbd5b/mujoco_demo/THIRD_PARTY_NOTICES.md)

## Linux 实时仿真（2026-12-21）

从本目录运行。先按上文生成场景、创建全新的 `$run/ipc` 并启动 LightNav 推理进程。将原来的仿真和窗口命令替换为以下命令。实时窗口需要系统 Python 的 PyGObject、GTK 3 和 GdkPixbuf。本机使用 RTX 5090 推理，RTX 3090 渲染，单卡环境可去掉 `MUJOCO_EGL_DEVICE_ID=1`。

```bash
MUJOCO_GL=egl MUJOCO_EGL_DEVICE_ID=1 "$SIM_PYTHON" live_apartment.py "$run" --realtime --route-supervised &
sim=$!
/usr/bin/python3 realtime_window.py "$run"
wait "$sim"
"$SIM_PYTHON" diagnose_drive.py "$run"
```

使用普通窗口，空格暂停或继续，左键拖动旋转，滚轮缩放，关闭窗口退出。需要保留模型停车行为时去掉 `--route-supervised`。要测量无界面物理和推理性能可使用 `--realtime --headless`，此时无需启动窗口。省略 `--realtime` 保留之前按仿真时间同步推理的实验方式。

- 第一条预测到达后开始计时。物理步长 2 ms，每 10 ms 对齐墙钟时间，每 20 ms 更新跟踪目标，每 50 ms 记录速度和加速度。暂停时间和首次加载不计入 `wall_s`。
- 相机以 10 Hz 采集。只允许一个未完成请求，按采集姿态把返回的航点转换到世界坐标，再按当前姿态选点。目标过近、偏差过大或采集时间超过 1.6 s 时回到参考路线。行驶时连续 2.5 s 没有及时响应就执行 0.6 s 平滑制动，并记录 `inference timeout`。首次等待单独限时 600 s。
- 默认每 100 ms 预检前进弧。巡航检查 0.20 m，终点减速阶段根据剩余速度曲线积分缩短检查范围，保留 0.02 m 余量。每个物理步继续检查实际非地面接触。该预检只适用于本静态仿真场景。
- 独立进程执行点云扫描和画面渲染。显示端只取最新可用帧，点云可能比车身画面滞后一个或多个采样周期。渲染窗口关闭阴影和多重采样，推理相机保留原设置。
- `render.csv`、`scans.csv` 和 `display-gtk.csv` 的第一列是单调时钟秒数，平均频率可用首末时间差和间隔数计算。窗口日志统计应用提交给 GTK 的画面，远程桌面传输和显示器刷新另计。`rounds.jsonl` 中的 `age_s` 从仿真采集时刻算起，包含渲染、进程间通信、推理和接收等待。

<a id="lightnav-latency"></a>

## LightNav 延迟对照实验（2026-12-21）

默认配置保留官方 VLNCE 检查点的 SlowFast 历史策略。该策略会从整段历史中选帧，单改 `num_history_frames` 无法限制缓存长度。新增的实验选项 `--recent-frames 8` 每轮重置模型的观测历史和相对时间，再按顺序送入最多 8 张最新 RGB 帧。此设置会丢失远期上下文。小车仍以 10 Hz 采集相机图像，底盘指令与碰撞保护保持原设置。

按上文准备场景、模型与环境变量。在本目录运行以下命令即可测试短历史模式。若只需保存画面和统计数据，可省略窗口命令。每次实验使用新的输出目录。

```bash
run=$(mktemp -d)
mkdir "$run/ipc"
"$INFER_PYTHON" ../habitat_export/lightnav_worker.py \
  "$LIGHTNAV_SOURCE" "$LIGHTNAV_MODEL" "$run/ipc" --recent-frames 8 &
worker=$!
trap 'kill "$worker" 2>/dev/null || true' EXIT
"$SIM_PYTHON" live_apartment.py "$run" --realtime --route-supervised \
  --request-interval-ms 200 &
sim=$!
/usr/bin/python3 realtime_window.py "$run"
wait "$sim"
kill "$worker" 2>/dev/null || true
trap - EXIT
"$SIM_PYTHON" inference_report.py "$run"
"$SIM_PYTHON" diagnose_drive.py "$run"
```

要恢复原有设置，去掉这两个实验选项。最小请求间隔默认 600 ms，可在 100–1000 ms 之间按 100 ms 步长选择。200 ms 允许每秒最多发起 5 次请求，实际频率还受前一条响应时间限制。每轮只保留一个在途请求。

| 同一条公寓路线，各跑一次 | 原实时基线 | 8 帧窗口 | 4 帧窗口与可选加速库 |
| --- | ---: | ---: | ---: |
| 推理总轮数（含起步） | 90 | 137 | 177 |
| 行驶期间返回频率 | 0.87 Hz | 1.33 Hz | 1.73 Hz |
| 采集至接收的仿真时间中位数 | 1.10 s | 0.70 s | 0.54 s |
| 超过 1 s 预测时域的回复 | 82 / 89 | 0 / 136 | 0 / 176 |
| 行驶期间选中模型点的轮数 | 11 / 89 | 55 / 136 | 60 / 176 |
| 终点误差 | 10.35 mm | 9.88 mm | 10.32 mm |
| 非地面接触 | 0 | 0 | 0 |

统计回复延迟与选点比例时排除开车前静止等待的首轮。8 帧和 4 帧实验分别有 81 轮和 116 轮仅依靠路线恢复。两组均使用 200 ms 最小请求间隔和 5 ms 轮询。4 帧实验使用 `--recent-frames 4`，另在隔离目录加载 fla-core 0.6.2、flash-linear-attention 0.6.2 和 Triton 3.9.0，先预热内核并重启推理进程。未安装 causal-conv1d，部分算子仍走 PyTorch。以上配置同时改变多项变量，无法单独归因于历史长度或加速库。单场景结果无法推断模型在长程指令下的导航能力。

`inference_report.py` 可接受多个运行目录。新增的 `timing_ms` 字段使用同机单调时钟。8 帧实测端到端中位数为 700 ms，模型调用约 606 ms（其中生成约 590 ms），图像观测处理约 51 ms，相机渲染与请求传递约 24 ms，读取约 6 ms，返回和轮询约 10 ms。各项中位数单独计算。原始 `age_s` 仍按仿真时间计量，用于预测有效期判断。

<a id="vehicle-input"></a>

## 本体输入与点云限速

[推理进程](../habitat_export/lightnav_worker.py)在 `agent.reset` 时传入 [LightNav 本体描述](https://github.com/lightorigins/LightNav-0.5/blob/main/src/lightnav/embodiment.py)。底盘类型为 `Ackermann steering`，等效半径 0.35 m，高度 0.75 m。这里的半径描述车体大小，与后轴最小转弯半径是两个参数。

速度先验 1.52 m/s 和 3.142 rad/s 同时参与提示词和轨迹反归一化。固定动作编码 `[155, 6, 188]`，只将线速度先验改为 1.60 m/s，末点前向位移从 1.250 m 变为 1.315 m。当前 VLNCE 检查点的 `check_prior` 接受约 1.434–1.702 m/s 和 2.985–3.299 rad/s。直接代入巡航速度 0.25 m/s 和该速度下的最大转向角速度 0.328 rad/s 会被拒绝。系统保留官方校验，由跟踪器限制执行速度、曲率和转向变化率。

在上方 8 帧示例中，将仿真命令替换为下列命令。两个开关均默认关闭，可独立使用。

```bash
"$SIM_PYTHON" live_apartment.py "$run" --realtime --route-supervised \
  --request-interval-ms 200 --vehicle-hint --lidar-guard &
```

- `--vehicle-hint` 在任务文本中追加轴距 0.435 m、后轴最小转弯半径 0.762 m、仅前进和无法原地旋转。半径由轴距、轮距 0.450 m 和内轮最大转角 39° 推算。查看 `rounds.jsonl` 中的 `hint` 可核查实际输入。
- `--lidar-guard` 改用 10 Hz 模拟点云预估停车距离。按采集位姿补偿后，控制器以 50 Hz 检查车体高度 0.055–0.75 m 的回波，以 1.5 cm 平面栅格保留最近 7 s 的观测，沿当前和目标曲率分别前探 0.60 m，取更短的可用距离。先以 1 cm 步长搜索，再将首个命中区间细分到 1 mm。按 0.15 s 反应时间、0.30 m/s² 减速度和 8 cm 余量计算速度目标。空帧、非有限回波、超过 0.30 s 未更新或距离降至 8.1 cm 时锁定停车。
- `guard.csv` 记录控制时刻、扫描时刻、估算距离、速度上限、更新前的指令和停车原因。制动期间指令可能短时高于目标上限。终点减速期间触发雷达停车时，仍需距目标小于 0.18 m 且速度低于 0.01 m/s 才判为到达。检查 `scene_contacts.json` 中的 `guard_reason` 可区分停车原因。

### 固定画面验证

从实时基线抽取 12 个时刻，按 10 Hz 重绘每组最多 8 帧 RGB，每组重置历史并保持路线提示一致。仅将 `point_turn` 改为 `Ackermann steering` 时，6 组轨迹编码改变。再追加几何提示时，4 组编码改变。三组分别有 6、6、5 次输出 `<rotl>` 或 `<rotr>`。例如首组追加提示后，末点前向仅 5 mm，航向却变化 1.44 rad。模型仍可能给出底盘难以执行的动作。[逐组编码与末点](../../../docs/results/procthor_val2/20261221/embodiment.json)

运行 `"$SIM_PYTHON" -m unittest test_realtime test_lidar_guard` 检查几何、限速和扫描中断。生成公寓 XML 后，测试还会在内存中添加 0.8 m 高的箱体，验证停车和断流。雷达不参与模型推理，也没有绕障重规划。全局路线仍使用已知场景，点云补偿默认依赖仿真位姿，启用 `--scan-map` 后使用编码器和点云配准。近场低障碍仍可能漏检，详见下方专项验证。

### 路线监督下的联合测试

8 帧模式下同时开启两个选项，实驶 25.199 m，耗时 103.50 s。终点附近由雷达触发停车，误差 2.92 cm，非地面接触 0 次。行驶中 53/136 轮融合模型航点，其余依靠路线恢复。50 ms 切向加速度绝对峰值为 0.298 m/s²，2 ms 差分峰值为 1.277 m/s²。两次试验同时改变了距离分辨率和停车阈值，异步推理时序也有差别。[两次运行指标](../../../docs/results/procthor_val2/20261221/guard.json)

## 长程迁移回归

[逐轮日志与验收口径](../../../docs/experiments/lightnav_transfer.md)记录了未通过的试验和复测数据。本节仅执行离线处理和无窗口仿真。需先按前文生成 `apartment_rover.xml`，准备独立的推理和仿真 Python 环境。驱动离线回放还需要 PyYAML。

```bash
export LIGHTNAV_SOURCE LIGHTNAV_MODEL INFER_PYTHON
# 若推理依赖装在环境外，另设置 INFER_PYTHONPATH
export MUJOCO_GL=egl OPENBLAS_NUM_THREADS=1 HF_HUB_OFFLINE=1
lab=$(mktemp -d)
"$SIM_PYTHON" transfer_suite.py "$lab" > "$lab.json"
"$SIM_PYTHON" transfer_suite.py "$lab" --audit-only
"$SIM_PYTHON" driver_replay.py "$lab"/{rooms,wide}{Nominal,17,43}
```

使用绝对路径设置环境变量。脚本生成原厨房路线、加大净空的厨房路线及点云地图，再串行运行两条路线的正常和两个扰动配置。六项运行目录分别保存启动参数、推理日志、50 Hz 定位误差、轨迹、接触、雷达、500 Hz 执行指令及重放检查。回归未通过时脚本以非零状态退出，保留失败数据。仅审计现有结果可用 `--audit-only`。仿真运行时序受 GPU 负载影响，种子只固定传感器噪声序列。

- `--horizon` 使用重定时多航点拟合和弯道速度上限，`--vehicle-hint` 仍只影响任务文本。
- `--scan-map map.npy` 要求启用 `--lidar-guard`。编码器积分给出位姿初值，雷达 ICP 在采集时刻修正位置与航向，并将修正传播到当前帧。地图采用两条原始路线采样，重新规划厨房路线后未重建地图。地图构建用仿真已知采样位置，在线跟踪依赖已知起点和参考路线。仿真真值保留用于生成传感器、接触与终点判定、统计及重放。
- `--route` 接受同起点的预规划文件。固定地图面板无法显示其他路线，运行时需用 `--headless`。用 `--stress-seed 17` 或 `--stress-seed 43` 显式启用扰动。
- `driver_replay.py` 只在内存里调用驱动控制器，以 50 Hz 对比默认参数和仿真几何。无 ROS 发布、设备初始化或真实电机反馈。

专项复测可在同一环境中运行以下命令。故障测试每次使用新目录，故障前的回包只用于触发控制流程。障碍物工具会记录碰撞和未停车用例，不能仅按退出码判断结果。

```bash
for fault in map scan inference; do
  "$SIM_PYTHON" fault_replay.py "$fault" "$lab/fault-$fault" "$lab/map.npy" \
    --records "$lab/roomsNominal/rounds.jsonl"
done
"$SIM_PYTHON" obstacle_probe.py --tilt 23
"$SIM_PYTHON" obstacle_probe.py --tilt 33
"$SIM_PYTHON" -m unittest discover
(cd ../habitat_export && "$SIM_PYTHON" -m unittest test_lightnav_worker)
```

### 预留转向余量

驱动配置的默认轴距 0.56 m 和虚拟前轮转角上限 0.55 rad 对应几何曲率上限约 1.095 m⁻¹。该配置尚未实车标定。附加试验把五房间和厨房路线的规划曲率分别限制在 0.94 和 0.99 m⁻¹，局部控制上限设为 1.09 m⁻¹，为跟踪误差留出修正空间。全局路线重新搜索，原目标保持不变。

```bash
reserve=$(mktemp -d)
"$SIM_PYTHON" transfer_suite.py "$reserve" --reserve > "$reserve.json"
"$SIM_PYTHON" transfer_suite.py "$reserve" --reserve --audit-only
```

此附加批次运行五房间和厨房各一次，均使用扰动种子 17。通过 `--guard-delay-ms 80` 为 60 ms 的命令延迟和 20 ms 指令保持额外留出制动距离。审计读取驱动 YAML 并用内存执行器检查转角限幅与看门狗。通过条件还包括每条路线至少 20 m、实际停车位置同时距规划终点与原目标不超过 0.10 m、无非地面接触、定位和加速度达标、重放通过。

单独规划用 `build_route.py "$LIGHTNAV_SOURCE" --alternate <新文件> --clearance-target <原路线> --curvature-cap 0.94 --envelope standard`。包络选项 `standard`、`medium`、`wide` 的半长和半宽依次为 (0.37, 0.32)、(0.39, 0.345)、(0.415, 0.37) m。规划上限同时写入路线文件。仿真默认沿用该值，显式添加 `--curvature-cap 1.09` 才启用更大的跟踪余量，上限不得超过 MJCF 能力。原有无曲率字段的路线只限制执行端可能导致提前停车，详见[迁移日志](../../../docs/experiments/lightnav_transfer.md)。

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
- 每 100 ms 预检前进弧。巡航检查 0.20 m，终点减速阶段根据剩余速度曲线积分缩短检查范围，保留 0.02 m 余量。每个物理步继续检查实际非地面接触。该预检只适用于本静态仿真场景。
- 独立进程执行点云扫描和画面渲染。显示端只取最新可用帧，点云可能比车身画面滞后一个或多个采样周期。渲染窗口关闭阴影和多重采样，推理相机保留原设置。
- `render.csv`、`scans.csv` 和 `display-gtk.csv` 的第一列是单调时钟秒数，平均频率可用首末时间差和间隔数计算。窗口日志统计应用提交给 GTK 的画面，远程桌面传输和显示器刷新另计。`rounds.jsonl` 中的 `age_s` 从仿真采集时刻算起，包含渲染、进程间通信、推理和接收等待。

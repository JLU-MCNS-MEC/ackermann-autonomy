# 3030 阿克曼小车公寓测试与行驶诊断

[保存的停车现场](example/dashboard.jpg) 同时显示车外视角、Gemini RGB、房间俯视图、车身局部图、点云、执行目标和运动曲线。绿点表示模型的 10 个原始预测，黄点表示控制器的执行目标。航点以米、弧度表示，坐标顺序为前、左、航向。地图上方为 MuJoCo 世界 +Y。

![停车现场](example/dashboard.jpg)

## 已记录的结果

参考路线全长 25.13 m，从世界坐标 (8.20, 13.60) 出发，经过 5 个房间，终点为 (2.80, 2.22)。沿参考路线检查了 517 个姿态。示例保存的是一次在第 52 轮停止的闭环实验，停车位置为 (11.934, 9.733) m。模型请求原地转向，控制器未找到可通行的前进目标。按原始控制重放的非地面接触计数为 0，停车时右前轮和最近门框的碰撞几何间隙为 0.259 m。

- [规划路线和朝向](reference_route.json) 与 [房间图](reference_route.png)
- [模型输出、选择理由对应的状态、目标来源和执行轨迹](example/rounds.jsonl)
- [运动遥测](example/drive_telemetry.csv)、[接触检查](example/scene_contacts.json) 和 [停车间隙](example/stop_clearance.json)

场景使用原生 MuJoCo 底盘模型，物理步长为 2 ms。每轮依据 Gemini 图像和局部路线提示预测 10 个 SE(2) 航点，按转角和碰撞约束选点。原地转向意图可转换为前进弧；使用参考路线恢复时，窗口显示对应来源。驱动指令为 0.25 m/s，每段约 0.14 m 后重新规划。曲线按仿真时间显示平面速率和 50 ms 速率差分。重放日志对照逐段实测位置。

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

原场景与 THOR 资产由 Allen Institute for AI 创建，按 CC BY 4.0 发布。底盘与交互诊断代码在本仓库中，场景纹理、第三方网格和模型权重由各自来源提供。[LightNav 官方示例](https://github.com/lightorigins/LightNav-0.5/tree/182f5b0e8e5f647dd81ef554fb2fd65c80fbbd5b/mujoco_demo) · [场景资产声明](https://github.com/lightorigins/LightNav-0.5/blob/182f5b0e8e5f647dd81ef554fb2fd65c80fbbd5b/mujoco_demo/THIRD_PARTY_NOTICES.md)

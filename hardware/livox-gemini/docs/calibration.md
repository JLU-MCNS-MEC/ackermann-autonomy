# 标定记录和复核

## 版本时间线

| 日期 | 内容 | 用途 |
| --- | --- | --- |
| 2026-12-05 至 06 日早期 | 背景检查发现相机与雷达相对位置改变 | 未作为外参基线 |
| [12 月 6 日](../calibration/2026-12-06/) | 四组拟合，两组验证，中位误差 4.29、6.00 mm | 第一份已核对的旧配置 |
| [12 月 7 日](../calibration/2026-12-07/) | SDK RGB 20 ms、深度 38 ms | 历史采集方式 |
| [12 月 11 日](../calibration/2026-12-11/) | 重新标定。候选结果与后续通过验证的文件分开保存，后者中位误差 5.39、5.41 mm。另采 edge-07、edge-08 板边验证 | 第二份旧配置，板边图只在本机 |
| [12 月 13 日](../calibration/2026-12-13/rig/) | 共用固定支架，四组平面初解，随后固定旋转并修正平移 | **当前启用**，完整结果在 [config](../config/livox-gemini-extrinsics.json) |
| [12 月 13 日动态标定](../calibration/2026-12-13/timing/) | 同一支架，V4L2 的 ColorFeed 接收时间 | **当前启用**，RGB 减 28 ms |

## 方向、单位及独立验证

使用 9 × 6 个内角点，横纵方向均按四格 119 mm，单格 29.75 mm。配对 RGB 左右各 0.45 秒的雷达窗口用于板面评分。pose-01 至 04 拟合，pose-05 和 06 不参与拟合。

`p_rgb = R_rgb_from_livox @ p_livox + t_rgb_from_livox`，单位为米。请从 JSON 读取完整精度。平移约为 (21.689, −50.132, −18.597) mm。初解到终值的平移修正约为 (+9.788, +3.942, +1.027) mm。板边修正依赖棋盘与背板对称的假设，使用前四姿态的完整扫描。TF 广播子坐标系位姿时要取逆。

| 留出组 | 板面点数 | 平面距离中位数 | P90 | 板面法向误差 | 图像角点 RMS |
| --- | ---: | ---: | ---: | ---: | ---: |
| pose-05 | 244 | 5.91 mm | 13.85 mm | 2.859° | 0.401 px |
| pose-06 | 253 | 6.83 mm | 14.14 mm | 1.366° | 0.760 px |

这些是各次摆板的验证指标，不同安装方式不能只按中位数选用外参。1440p 内参来自对 1080p 参数的尺度和偏移校验，760 个内点，匹配中位误差 0.434 px。它和板面距离是不同指标。

| 动态记录 | RGB 棋盘帧 | 轨迹法 | 前半 / 后半 | 点到平面法 |
| --- | ---: | ---: | ---: | ---: |
| motion-01 | 667 | 26 ms | 22 / 32 ms | 30 ms |
| motion-02 | 697 | 28 ms | 26 / 28 ms | 27 ms |

四个估计的均值为 27.75 ms，取整后使用 28 ms。有效时间为 `t_livox = t_rgb_host_receive - 0.028 s`。live_fusion.py 已在发布前补偿，订阅端不要再扣一次。该偏差包含采集和传输延迟，不能据此认定已经硬件同步。

## 原始材料与复现边界

已部署外参原文件 SHA-256 为 `f496fa50d150dd4f8cd21d4112ef9079b37293feb04ce68c3cce5b39ad0d26a0`。整理版把 calibration_session、initial_solution、capture 改为相对路径，时间配置内指向外参的哈希按整理版重算。矩阵、校正量及时间数值均未改变。六组检查文件含各自 ROI。照片、投影图、完整扫描和未修改的配置另存本机。

当前 calibrate_a4.py 可以重建初解，measure_sync_offset.py 可以重建两轮轨迹法结果。没有找到独立的板边平移优化和动态点到平面搜索脚本。保留了初解、修正向量、方法说明、各轮比较和最终结果。verify.py 检查这些记录彼此一致，不能用旧修正量代替新支架的优化。

## 新一轮采集

先启动雷达与定位，停止其他占用相机的程序。保持设备固定，只移动标定板。每个命令单独执行，等现场准备好再开始下一组。以下均从工作区根目录运行。

```bash
session="camera/captures/a4-$(date +%Y%m%d-%H%M%S)"
camera/capture_a4.sh background "$session"
# 放好第一组后执行。单次保持静止约 18 秒。
camera/capture_a4.sh shot "$session" pose-01
python3 camera/check_a4_rig.py "$session/background" "$session/pose-01" --square-mm 29.75
python3 camera/calibrate_a4.py inspect "$session" --scene pose-01 --square-x-mm 29.75 --square-y-mm 29.75 --rgb-window-half-s 0.45
```

依次采 pose-02 至 pose-06，每组检查 54 个角点、板面点数和背景稳定性。必要时在对应姿态文件夹提供 lidar-board-roi.json，依次为 x、y、z 的上下限，单位米。按现场确定范围。旧程序默认格距 25 mm，本棋盘必须显式传入 29.75。

```bash
python3 camera/calibrate_a4.py solve "$session" --square-x-mm 29.75 --square-y-mm 29.75 --rgb-window-half-s 0.45 --validation pose-05 pose-06
```

结果写入独立 result-*，不会覆盖生效配置。查看验证投影、板边偏差和遮挡。检查通过并备份旧配置以后再切换。更改外参后要重新验证时间补偿。

动态采集时保持棋盘正对镜头，在共视区前后移动。以下命令每轮使用新目录，至少两轮。运动前准备好棋盘，30 秒内保持可见。

```bash
motion="camera/captures/motion-$(date +%Y%m%d-%H%M%S)"
mkdir -p "$motion"
cp config/livox-gemini-extrinsics.json "$motion/extrinsics.json"
camera/capture_sync.sh "$motion" 24 --rgb-motion
python3 camera/measure_sync_offset.py "$motion"
```

使用 --rgb-motion 才走当前 RGB 通道。结果写入该轮的 measured-time-offset.json，核对前后半段重复性。不要直接把单轮估计替换进运行配置。

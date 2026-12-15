# Livox MID-360S 与 Gemini Pro 彩色建图

本目录是 2026-12-14 整理的独立 ROS 2 Jazzy 工作区。以 12 月 13 日固定支架标定和移动建图版本为准。现有底盘仿真、LightNav 和实车控制不在此目录中。

| 要找的内容 | 入口 |
| --- | --- |
| 首次入库范围、验证结果和待办 | [变更记录](CHANGELOG.md) |
| 生效的雷达到 RGB 外参 | [livox-gemini-extrinsics.json](config/livox-gemini-extrinsics.json) |
| 2560 × 1440 内参与畸变、两轮动态时差 | [相机配置](config/gemini-rgb-1440p.json) · [时间配置](config/livox-gemini-timing.json) |
| 三次外参结果、六组观测和再标定命令 | [标定记录](docs/calibration.md) · [历史文件](calibration/) |
| FAST-LIO2、雷达驱动及相机工具的构建 | [环境与恢复](docs/build.md) · [上游版本](revisions.json) · [本地修改](patches/fast-lio2.patch) |
| 实时融合、移动建图、保存和高斯预览 | [操作和代码索引](docs/pipeline.md) · [原生着色模块](camera/mobile_native/README.md) |
| 离线检查 | 从本目录执行 `python3 tools/verify.py`，只需 Python 3、NumPy、PyYAML 与 Bash |

## 当前使用方式

- FAST-LIO2 使用雷达和 IMU 定位。启用重力调平，雷达相对支架的倾角已经体现在实测外参中。不要在投影链上再旋转 30°。
- Gemini Pro 仅通过 V4L2 提供 MJPG 彩色图，目标 30 Hz。距离来自 Livox。深度相机和早期 SDK 程序保留供查阅。
- 用主机接收时间减 28 ms 对齐 RGB。移动建图有独立 JPEG 通道，不能用 RViz 刷新率判断相机帧率。
- 所有配置都是该套硬件的快照。更换安装关系、分辨率或时间戳来源后需重新验证。未提供车体后轴到 IMU 的实测变换。

## 归档边界

保留 camera、config 及工作区根目录之间的相对位置，原脚本依赖该结构。部署时复制到独立目录，避免两个工作区被同一次 colcon 构建发现。构建产物、原始照片、点云、日志、SDK 二进制、完整场景、聊天记录均不属于此包。保留设备专网配置和网卡名，换机前核对。桌面入口及用户服务只提供模板，不自动注册。

本目录没有指定统一发布许可。上游源代码许可及 SDK、Brush 分发条件应分别核对。归档用的校验清单见 SHA256SUMS。

原生模块 [mobile_native](camera/mobile_native/package.xml) 保留原有 Proprietary 声明。

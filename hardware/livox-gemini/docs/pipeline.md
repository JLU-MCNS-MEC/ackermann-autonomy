# 操作与代码索引

## 启动前

核对 config/mid360s.json 和启动脚本中的设备专网。原主机为 enp48s0、192.168.1.5/24，雷达为 192.168.1.193。网口检查也在 run.sh、start-pointcloud.sh、toggle-pointcloud.sh、camera/capture_a4.sh、camera/capture_sync.sh 中。start-pointcloud.sh 在接口没有地址时可能启用 NetworkManager 的 FAST-LIO2 Livox 连接。

在部署工作区执行。以下启动入口按用途选择，避免重复启动后端和多个进程抢占相机。原工作区与副本共用同名的用户服务和锁。

| 操作 | 入口与注意事项 |
| --- | --- |
| 雷达和 FAST-LIO2 后端 | ./run.sh。或 ./start-pointcloud.sh 启动带 RViz 的点云查看，./toggle-pointcloud.sh 切换服务 |
| 仅预览稠密雷达 | ./start-livox-dense-view.sh 与 camera/livox_dense_view.py，需要雷达数据 |
| RGB 与雷达实时融合 | camera/start-live-fusion.sh，已有移动建图时可附加预览 |
| 保存当前帧 | camera/save-current-scene.sh --open，通过 /gemini_livox/save_scene 调用融合节点 |
| 移动建图 | camera/toggle-mobile-scene.sh 启停，调用 run-mobile-scene.sh。再次执行将停止并保存当前会话 |
| 高斯场景 | camera/start-gaussian-scene.sh 使用已完成的场景和 RGB 关键帧，训练与查看由 gaussian_scene.py、gaussian_view.py 及 gaussian_viewer.html 提供 |
| 可选离线贴图 | camera/start-offline-texture.sh、offline_texture.py、texture_viewer.html。默认流程未启用，Gaussian 脚本仍复用其中的读取函数 |

## 数据流

1. config/mid360s.launch.py 启动 Livox 驱动和 FAST-LIO2。驱动 publish_freq 配置 30.0，FAST-LIO2 的 preprocess.scan_rate 保留 10。前者是配置目标，后者是预处理参数。现场接收速率要分别测量。定位抽样与稠密建图分开，移动建图读取 /livox/lidar 原始 CustomMsg。
2. /livox/imu 与雷达点进入 FAST-LIO2，位姿 /Odometry 对应 camera_init → body。body 是惯性系设备坐标，camera_init 是本次启动的局部参考。静止初始化时估计重力。camera/publish_livox_gemini_tf.py 发布 body → livox_frame → gemini_rgb_optical_frame。
3. camera/rgb_livox.py 使用 preview_mjpeg.py 中的设备查找，选择 2bc5:0511 的彩色接口。主链读取 2560 × 1440 MJPG。单独运行 preview_mjpeg.py 属于早期 1080p 预览。livox_geometry.py 实现扫描运动补偿。
4. camera/live_fusion.py 发布彩色点云 /gemini_livox/points_rgb。移动建图独立接收 /gemini_livox/mapping/rgb_jpeg、livox_range_rgb 和 livox_range_calibration。距离图来自雷达，保留 rgbd_opencl.py 和 .cl 等共享代码。
5. camera/mobile_scene.py 组织地图、关键帧和场景导出。mobile_tsdf.py 与 OpenCL 内核负责表面融合。[mobile_native](../camera/mobile_native/README.md) 实现 1 cm 点云体素、可见性检查、历史灰点补色、多视角择优和 RViz 增量显示。无可靠观测时保留未着色点。
6. 输出位于用户文档下的三维场景目录。移动场景包含 Scene.ply、Scene.json、Scene.html、地图俯视.png 及 Keyframes/manifest.json。高斯场景单独导出。配套网页模板不能省略。

## 标定与历史文件

- capture_a4.sh、collect_livox.py、check_a4_rig.py、calibrate_a4.py 对应空场、静态采集、支架稳定性与空间求解。
- capture_sync.sh、record_color_sync.py、record_livox_sync.py、measure_sync_offset.py 对应动态时间标定。具体参数见 [标定记录](calibration.md)。
- camera_only_preview.py、native_dense_preview.py、capture_pair.sh、capture_depth.cpp、capture_rgbd.cpp、record_rgb_sync.cpp、record_rgbd_sync.py、measure_rgbd_sync.py、probe_alignment.cpp 等用于早期深度、对齐和 SDK 试验。这些入口可能开启深度流，勿当作当前 RGB 入口。
- 移动场景不是持久定位地图。接入小车前仍需测量车体外参，统一 TF 发布权，另行验证车速、重定位和时间基准。

## 2026-12-13 场景留档

21:30 开始的一次移动场景包含 6,073,791 个雷达点，208 帧 RGB 关键帧，已着色 2,561,297 点，约占全图 42.17%。其中历史投影首次补色 1,383,845 点。全图包含相机视野之外的点，该比例不代表共视区覆盖率。已留存 [数值摘要](scene-metrics.json)，场景图像、地图和训练产物只保留在本机。

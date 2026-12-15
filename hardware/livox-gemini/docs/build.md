# 工作区恢复

## 环境与来源

使用 Ubuntu 24.04 x86_64、ROS 2 Jazzy、系统 Python 3.12、CMake、colcon 和 Bash。开发依赖包括 PCL 与 ROS 接口、Eigen、OpenMP、OpenCL 头文件和 ICD、pybind11、Qt5、RViz 与 OGRE。建图用 NVIDIA OpenCL 设备。系统 Python 需要 rclpy、消息包、tf2_ros、NumPy、SciPy、OpenCV、PyYAML、PyOpenCL。桌面入口使用 systemd 用户会话、NetworkManager、notify-send、Zenity 和 RViz。编译使用桌面系统已有的开发包，未在空白系统安装测试。

[revisions.json](../revisions.json) 记录四个上游仓库提交。三份原始源码压缩包单独存放，FAST_LIO_ROS2 包已包含 ikd-Tree。实际使用的 FAST-LIO2 工作区修改分布在 CMakeLists.txt、laserMapping.cpp、IMU_Processing.hpp、gpu_mapping.cpp 和 gpu_mapping.hpp，对应 GPU 计算、重力初始化及其构建配置。Livox SDK 源码与归档一致，驱动另将 package_ROS2.xml 复制为 package.xml。

## 在空白目录中恢复

先将本目录复制到独立可写的工作区。勿在已经有 src 的运行目录解包。此处假定源码包目录仍与整理包相邻。没有这三份压缩包时可以独立查阅脚本、配置和执行 verify.py。仅靠本目录无法离线重建上游项目。

```bash
python3 tools/verify.py
sha256sum -c SHA256SUMS
tools/restore.sh ../local-only/archives
tools/build.sh
uv pip install --python camera/.mobile-deps/venv/bin/python --no-deps -r tools/mobile-requirements.txt
tools/test-native.sh
```

restore.sh 会先按 patches/archives.sha256 验证原始压缩包，处理换行、应用补丁并恢复 ROS 2 驱动描述。build.sh 只在工作区内安装 SDK、ROS 包、原生模块和 RViz 插件。移动建图的 venv 复用系统科学计算包，另外两项依赖为 scikit-image 0.25.2、lazy-loader 0.4。上述 uv 命令需要本机提供 uv 及依赖缓存或可用的下载源。运行工具请避免混用 Conda、其他工作区的 ROS 环境。

如仅从上游取源码，可按 revisions.json 取对应版本，在 src/FAST_LIO_ROS2/include/ikd-Tree 放入锁定提交。按 tools/restore.sh 中解包以后的步骤设置驱动 package.xml、统一换行和应用补丁。上游重新打包的文件哈希可能不同，应单独核对来源。

## 可选工具

- python3 tools/templates.py 在 desktop/generated 生成八个快捷方式和一个 TF 用户服务，未自动安装、启用或替换系统文件。若原 TF 服务仍运行，不要启动重复发布者。
- 高斯训练另需 Brush 0.3.0，查找位置为 vendor/brush-0.3.0/brush_app。保留源程序及网页模板，未包含 Brush 二进制或训练产物。
- 早期 RGB-D 实验依赖 Orbbec SDK 1.10.37 与单独编译的 capture-rgbd 等工具。当前 RGB 主链使用 V4L2，无需通过旧深度程序采集。

## 本机复核

2026-12-14 使用独立临时目录，恢复后与原工作区比较，FAST-LIO2 除运行 Log 外一致，驱动源码一致。Livox SDK 两个库、两个 ROS 包、mobile_cloud、mobile_display 均完成构建。移动建图模块导入成功，三项测试通过，覆盖可见性、择优着色和增量重放。第三方代码编译有警告。

如需使用私有记录，可执行 `tools/recheck.sh ../local-only/evidence/captures`。它会建立临时副本，重新计算六组平面初解和两次时差轨迹估计并逐字节比较，输出目录在开头打印。不同 OpenCV 或数值库可能引入浮点差异。此次未启动现场传感器、重新标定硬件或测试实车。

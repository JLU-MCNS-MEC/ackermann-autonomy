# Gazebo 仿真、诊断与车型替换

从仓库根目录执行，以下示例使用 Zsh。构建时仅扫描主工作区的 src 目录。

## 仿真

```bash
source /opt/ros/jazzy/setup.zsh
rosdep install --from-paths src --ignore-src -r -y
colcon build --base-paths src --symlink-install
source install/local_setup.zsh
ros2 launch ackermann_simulation sim.launch.py
```

默认会启动 Gazebo GUI、`ackermann_car`、圆角闭环赛道、相机、ROS-Gazebo bridge 和
视觉 PID 循迹节点。屏幕演示可以把速度降到 `0.10 m/s`：

```bash
ros2 launch ackermann_simulation sim.launch.py line_speed:=0.10
```

感知导航实例使用 Nav2 的 Smac Hybrid-A*、Regulated Pure Pursuit、costmap 和 Collision Monitor：

```bash
ros2 launch ackermann_simulation nav2_waypoint_nav.launch.py \
  send_waypoints:=true use_rviz:=true use_rqt_plots:=true
```

导航启动会关闭视觉循迹和未使用的 RGB-D 渲染，确保只有 Nav2 向底盘发布速度。MID-360
PointCloud2 直接进入全局和局部 VoxelLayer，并投影为 `/scan_nav` 供 Collision Monitor
使用。`use_rqt_plots:=true` 会打开实时速度曲线和导航判断曲线，RViz 车体上方同步显示
速度、转角、障碍距离、路径误差和安全动作。默认场景在不含内部障碍的地图上感知 Gazebo
中的未知箱体，绕行后在终点停车；传感器、TF、故障定位和开源方案比较见
[感知测试与导航路线](perception_navigation.md)。

完整的前进、倒车、刹车和转向验收，以及短直线、已知障碍、未知障碍和偏置终点四种静态
地图场景，见 [Nav2 轨迹点与激光避障说明](waypoint_obstacle_avoidance.md)。动力学
测试会把实际模型里程计写入 `/tmp/ackermann_dynamics_result.json`，并在 RViz 显示实测
轨迹。

需要量化导航效果时启用实验记录器：

```bash
ros2 launch ackermann_simulation \
  static_map_scenarios.launch.py \
  scenario:=unknown_obstacle record_experiment:=true \
  experiment_result_file:=/tmp/unknown_obstacle.json
```

它会生成 JSON 汇总和同名 CSV 原始采样，包含完成时间、行驶距离、横向误差、
速度跟踪 RMSE、最小障碍净空和避障决策次数。四场景实测结果见
[静态场景导航基线](experiments/static_navigation_baseline.md)。

## 辅助工具

查看相机画面可以另开终端执行：

```bash
source /opt/ros/jazzy/setup.zsh
source install/local_setup.zsh
ros2 run rqt_image_view rqt_image_view /camera/image_raw
```

如果当前终端激活了 Anaconda，ROS 依赖和 `colcon` 应使用系统 Python；先检查
`which python3`，必要时可先执行 `conda deactivate` 再构建。构建前若换过 Python
环境，建议先删除受影响包的 `build/<包名>` 目录，否则 CMake 会沿用缓存里的解释器路径。

## 检查话题

```bash
ros2 topic list
ros2 topic hz /camera/image_raw
ros2 topic echo /cmd_ackermann
ros2 topic echo /model/ackermann_car/odometry
ros2 topic echo /model/ackermann_car/wheel_odometry
ros2 topic echo /scan
ros2 topic echo /scan_nav
```

仅在仿真环境停用其他控制发布者后，才可进行手动指令测试。

```bash
ros2 topic pub --once /cmd_ackermann ackermann_msgs/msg/AckermannDriveStamped \
  "{drive: {speed: 0.2, steering_angle: 0.15}}"
```

## 替换车型

将新的 URDF/Xacro 文件传给同一个 launch：

```bash
ros2 launch ackermann_simulation sim.launch.py \
  robot_description_file:=/absolute/path/to/your_car.urdf.xacro
```

新模型需要保留或在模型内部更新 Gazebo 的 `AckermannSteering` 插件映射：

- 前轮转向关节：`left_steering_joint`、`right_steering_joint`
- 左右侧驱动轮关节：重复填写 `left_joint`、`right_joint`
- 根据实际车身修改 `wheel_base`、`wheel_separation`、`kingpin_width`、`wheel_radius`

循迹节点只依赖 `/camera/image_raw` 和 `/cmd_ackermann`，因此车体尺寸、外观和关节名称
可以独立变化。若换车后相机话题不同，只需在 launch 中调整相机 bridge 和 `image_topic`。

## 控制接口

视觉节点发布标准的 `ackermann_msgs/msg/AckermannDriveStamped`。适配节点使用

`angular.z = speed * tan(steering_angle) / wheelbase`

转换为 Gazebo 原生 Ackermann 插件需要的 `geometry_msgs/msg/Twist`，这样以后接真实车
底盘时可以替换适配层而保留上层循迹逻辑。

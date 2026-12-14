# Habitat-Sim / Habitat-Lab 导出资产包（已整合真实 MID360+Gemini 倾斜固定支架.STEP）

本目录由 `export_habitat.py` 从欧标 3030-1.8 阿克曼底盘参数化 CAD 工程自动导出，已直接整合真实 3D 打印支架 `../assets/MID360和Gemini倾斜固定支架.STEP`（实测 `102 × 78 × 56.4 mm`，精确前倾角 **`23.0°`**）。

## 文件清单
- `ackermann_rover_habitat.glb`：整车 3D 资产（Habitat 原生坐标系：`+X` 右 / `+Y` 上 / `-Z` 前、单位米）
- `ackermann_rover.urdf` + `meshes/`：可动关节 URDF（含前轮 `±39°` 转向关节及实测 `23.0°` 传感器固定 TF）
- `habitat_rover_config.py`：Habitat-Sim `AgentConfiguration` 与 `±39°` 阿克曼运动学更新函数

## 精确外参（Habitat 坐标系：`+X` 右 / `+Y` 上 / `-Z` 前）
- **Agent 碰撞体**：`radius = 0.35 m`，`height = 0.75 m`
- **Orbbec Gemini Pro（RGB-D）**：`position = [0.0, 0.5835, -0.1233]`，`orientation = [0.0, 0.0, 0.0]`，`hfov = 70°`
- **Livox Mid-360s（3D 雷达）**：`position = [0.0, 0.6474, -0.0973]`，`orientation = [-0.4014, 0.0, 0.0]`（实测前倾 **`-23.0°`**）
- **阿克曼极限**：内轮 `±39°`，轴距 `0.435 m`，轮距 `0.450 m`，最小中心转弯半径 `0.79 m`

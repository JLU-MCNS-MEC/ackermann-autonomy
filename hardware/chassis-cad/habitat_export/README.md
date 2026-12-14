# Habitat-Sim / Habitat-Lab 导出资产包

本目录由 `export_habitat.py` 从欧标 3030-1.8 阿克曼底盘参数化 CAD 工程自动导出，可直接放入 Habitat-Sim / Habitat-Lab 项目使用。

## 文件清单
- `ackermann_rover_habitat.glb`：整车 3D 资产（**已按 Habitat 原生坐标系导出：`+X` 右、`+Y` 上、`-Z` 前、单位米**，含 26 根底盘型材 + 260mm 增高架 + 45° 斜撑 + 隔板/托板 + 四轮 + Mid-360s/Gemini 支架）。
- `ackermann_rover.urdf` + `meshes/`：可动关节 URDF（含前两轮 `±39°` 转向关节、四轮滚动关节、以及 `gemini_pro_link` 与前倾 30° `livox_mid360s_link` 固定 TF）。
- `habitat_rover_config.py`：可直接 import 的 Habitat `AgentConfiguration`（内置 Orbbec Gemini Pro RGB+Depth 传感器外参、NavMesh 碰撞参数与 `±39°` 阿克曼运动学更新函数）。

## 关键外参（Habitat 坐标系：`+X` 右 / `+Y` 上 / `-Z` 前）
- **Agent 碰撞体**：`radius = 0.35 m`，`height = 0.75 m`
- **Orbbec Gemini Pro（RGB-D）**：`position = [0.0, 0.583, -0.142]`，`orientation = [0.0, 0.0, 0.0]`，`hfov = 70°`
- **Livox Mid-360s（3D 雷达）**：`position = [0.0, 0.655, -0.090]`，`orientation = [-0.5236, 0.0, 0.0]`（前倾 `-30°`）
- **阿克曼极限**：内轮 `±39°`，轴距 `0.435 m`，轮距 `0.450 m`，最小中心转弯半径 `0.79 m`

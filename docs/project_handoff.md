# 工程状态与会话交接

更新时间：2026-12-22。

## 仿真与机械模型同步（2026-12-22）

导航回归 34 项、支撑和净空测试 4 项通过。8 个 MuJoCo XML 分别加载并运行 100 步，位置均为有限值。本次未重跑长程任务。默认导航模型保持不变，S4 通过 [独立模型](../hardware/chassis-cad/mujoco/ackermann_s4.xml) 预览，上装网格仅供可视化，未验证实物刚度和振动。下料前仍需核实前撑安装跨距和角件定位耳。

## S4 买家自行攻 M3（2026-12-22）

保留原打印件和左右角码，S7 反装试验停用。采购以 [建恩询价单（自行攻 M3）](../hardware/chassis-cad/output/S4_self_M3.pdf) 为准，运行 `gjs order_s4_jianen.js --self-tap-m3` 生成。商家留 4 个 Ø2.5 通孔，买家攻 M3 × 0.5 通丝。2 个 M6 × 1.0 通丝仍由商家加工。S3-T 只表示攻丝完成后的状态。

## S4 顶板螺母空间复核（2026-12-22）

[检查示意](../hardware/chassis-cad/output/S4_nut_check.png)。按模型 3030L 角码，Y=26 两孔中心落在角码边缘，M3 螺杆及螺母均干涉。Y=61 两孔中心到角码边缘 7 mm，外径 10 mm 套筒尚余 2 mm。历史方案见 S3-T 全攻丝图和 [旧版建恩询价单](../hardware/chassis-cad/output/S4_jianen.pdf)。实物角码型号及尺寸仍需核实。

## 当前选用 S4 等长三斜撑（2026-12-21）

用户指定取消纵向连接梁，三根斜撑均为 150 mm，前端直连前横梁。保留 260 mm 单柱和 S3-T 全攻丝铝板。旧版 [S4 询价清单](../hardware/chassis-cad/output/S4_order.pdf)，直角码 4 套，斜边角件 6 套。运行 `python view_s4.py` 预览。前撑下料前请确认 [145 mm 安装跨距](../hardware/chassis-cad/output/S4_measure.png) 和底面定位耳。S5 和 S6 仅作备选。

## 备选 S5 铝板方案（2026-12-21）

用户选回 S5。采购使用 [S5 清单](../hardware/chassis-cad/output/S5_order.pdf) 和 [S3-T 全攻丝图](../hardware/chassis-cad/output/S3_T_tapped.pdf)。保留 130 mm 纵梁、100 mm 前撑及两根 150 mm 侧撑。柱长 260 mm，顶板 130 × 110 × 5 mm，四孔攻 M3、两孔攻 M6，均不沉头。运行 `python view_s4.py --s5` 查看。S6 留作备选，不合并采购。角件孔距、角码壁厚和车架净距仍待实测。

## S6 免顶板与 S5 纵梁（2026-12-21）

[S6 六视图](../hardware/chassis-cad/output/S6_details.png) · [询价单](../hardware/chassis-cad/output/S6_order.pdf) · [装配说明](../hardware/chassis-cad/output/S6_assembly.md)。在 `hardware/chassis-cad` 执行 `python build_s6.py`、`python view_s4.py --s6`（加 `--save` 出图）、`gjs order_s6.js`。替换为 s5 可重建保留顶板的版本。源模型依赖 S1_fit.step、assets/s3/90.step 和打印件原位几何，不覆盖默认导航模型。

两版均在上框 Y=90..220 加 130 mm 纵梁，4 只角码装两侧，前撑 100，左右各 150。按 E=27.53 的简模，前撑下孔距梁后端 109.64 mm，螺母前余量 12.36 mm，角件外轮廓余量 11.91 mm。S6 取消定制铝板，205 立柱 + 160 横梁 + 两根 80 托条，原打印件 70 × 35 孔组配 M3×10 和槽螺母。托条两个角码侧面须无耳。S5 仍用 260 立柱和 S3-T 顶板，清单互斥。

已验证实体干涉、两版 STEP 回读（74 / 90 件）、MuJoCo 视图及 `python -m unittest test_s5_clearance` 三项测试。待商家确认实物角件尺寸、槽螺母和型材截面，实装检查走线、电脑开合和动态振动。渲染隐藏电脑，未更新惯量。

## S4 建恩斜边角件反算（2026-12-21）

[试装六视图](../hardware/chassis-cad/output/S4_details.png) · [商家测量示意](../hardware/chassis-cad/output/S4_measure.png)。运行 `python build_s4.py`、`python view_s4.py --save` 和 `python dimension_s4.py`，交互预览去掉 --save。建恩 30 × 30 × 33 角件按简化截面、去耳、中心孔、假设壁厚和 4 mm 趾部建模。采用商家 M8×16、M6×12，顶板用 S3-T 全攻丝方案，柱脚和柱顶仍用 3030L。未覆盖原模型。回读有效 53 件，名义试装通过干涉检查。

两根横梁中心距 160，扣立柱半宽后为 145 mm。同款同向端面接槽、孔居中时，E 为槽侧 M6 孔口中心至 M8 端面贴合面的垂距。前撑长 = 145√2 − 2E。模型按 150 反推 E = 27.53048，非商家实测值。侧撑可横向调节。前撑需确认 E 或实装 145 mm 跨距后再下料，孔隙、定位耳及实物公差未验证。

## S3 市售斜边连接块（2026-12-21）

[六视图](../hardware/chassis-cad/output/S3_details.png) · [净用量](../hardware/chassis-cad/output/S3_bom.csv) · [选型和试装](../hardware/chassis-cad/output/S3_notes.md)。在 `hardware/chassis-cad` 下执行 `python build_s3.py` 和 `python view_s3.py --save`，交互查看时去掉 `--save`。读取 S1_fit.step 和 assets/s3 下两份厂商 STEP。只复用原立柱和 S1 顶板，三根斜撑均改为 150 mm 平切、端面攻 M8。6 块 3030-45、4 块 3030L，无前脚垫板。模型通过几何交叠检查，回读的上装 STEP 有效，共 53 件，与清单一致。桌面窗口已验证。定位耳去除条件、前横梁支承范围、简化螺母、型材中心孔和工具行程需要用实物验证，未进行振动与强度验证。未改导航默认模型。

## S2 单立柱上装连接件（2026-12-21）

[六视图](../hardware/chassis-cad/output/S2_details.png) · [采购清单](../hardware/chassis-cad/output/S2_bom.csv) · [上装 STEP](../hardware/chassis-cad/output/S2_support.step)。在 `hardware/chassis-cad` 下运行 `python build_s2.py`，输入为 S1_fit.step。运行 `python view_s2.py` 查看或加 `--save` 导出。保留 S1 顶板、型材和传感器位置。S2 前脚改用 90 × 50 × 5 垫板和两件镜像偏孔角码。侧撑上下端及前撑上端共 5 件 45° 角码，柱脚、柱顶各两件 90° 角码。采购清单为净用量。对新增件逐对及与底盘、支架做实体交叠检查，无正体积干涉，回读支架 STEP 有效且共 67 件，与 CSV 一致。

先将 20 个滑块螺母分配到立柱 7、三根斜撑 7、底盘前中横梁 4、最前横梁 2。槽端封闭时先拆端部连接。预装柱脚、斜撑、前垫板，校正后锁紧，装顶板，最后装传感器。核实槽截面、角码圆角和短柄扳手空间。螺纹简化，未验证强度、工具行程、振动和实物装配。

## S1 单立柱三斜撑试装方案（2026-12-21）

[对比图](../hardware/chassis-cad/output/S1_view.png) · [下料表](../hardware/chassis-cad/output/S1_cut.csv) · [单立柱孔位](../hardware/chassis-cad/output/S1_drill.pdf)。在 `hardware/chassis-cad` 执行 `python build_single.py` 重建 STEP、DXF、下料表和独立 XML，再执行 `python view_front_brace.py --single` 查看，加 `--save` 保存对比图。保留原模型。复用 U03 前横梁，取消重复的 M00 和顶部 M02。单柱中心 Y = 75 mm，顶板中心 Y = 90 mm，传感器安装姿态不变。全用 3030，柱长 260，左右撑长边各 227.99，前撑长边 235.06，前脚垫板厚 5，单位 mm。B 孔改为 (35,40)、(95,40)，不能沿用下方双柱图。

新件内部交叠检查、STEP 回读、DXF 审计和 MuJoCo 对比显示已通过。S1 为几何试装，XML 使用原车惯量，未模拟柔性。斜撑及柱脚紧固件未建模，需复核连接、笔记本开合、角码实物及振动后定版。

## P01 传感器顶板试装孔位（2026-12-21）

[孔位图](../hardware/chassis-cad/output/P01_drill.pdf) · [DXF](../hardware/chassis-cad/output/P01_plate.dxf) · [试装 STEP](../hardware/chassis-cad/output/P01_fit.step)。在 `hardware/chassis-cad` 下用 CadQuery、ezdxf 和 Matplotlib 执行 `python build_sensor_plate.py`，读取 `output/upgrade_kit_option1.step`，独立导出试装件，保留原总成。

顶板 130 × 110 × 5 mm，俯视以左后角为原点，向右为 X，朝相机为 Y。支架居中，选底面 8 孔中的外侧两排，X = 30、100，Y = 26、61。板上钻 Ø2.5 后攻 M3 × 0.5，STEP 仅含底孔。M02 顶槽上方 (51,55)、(79,55) 钻 Ø6.6，正面 90° 沉头大径暂取 Ø13.5。已检查模型中孔位、工具直杆空间和槽口对齐，回读 DXF 无审计错误，STEP 体积符合计算。加工前用实际螺钉试沉，核实槽中连接件、T 形螺母空间、线束和支架底部突出量。未开穿线孔，未实物试装。

## 传感器立柱中央前斜撑预览（2026-12-21）

[原车与改装对比](../hardware/chassis-cad/output/front_brace.png) · [新增件 STEP](../hardware/chassis-cad/output/front_brace.step)。在 `hardware/chassis-cad` 下运行 `python view_front_brace.py`，用 MuJoCo、NumPy、Pillow 和 Tk 交互预览。加 `--save` 输出对比图。重建模型用 CadQuery 2.8.0 执行 `python build_front_brace.py`，未覆盖默认车辆。新增件使用车体坐标，单位 mm。上支座跨接 X = ±45 的两立柱，销轴中心 (0,131,491)，下支座贴合前横梁顶面，销轴中心 (0,235,326)。单根 30 × 20 × 2 矩形管，孔距 195.04，管长 221.04，端部 R4。紧固件仅示意。

`python -m unittest test_front_brace` 通过，新增件顶点处于相机与雷达视场下方，前缘未超出框架。预览版 `mujoco/ackermann_front_brace.xml` 仅新增无质量、无碰撞的可视网格。未验证刚度、振动或真实安装可行性，需核实连接板与型材槽、紧固和销轴间隙再出加工图。

## 低速迁移附加回归（2026-12-21）

`transfer_suite.py --reserve` 采用种子 17、0.94 / 0.99 m⁻¹ 规划、1.09 m⁻¹ 跟踪、额外 80 ms 制动反应时间。两条路线均通过，实驶 20.28 / 34.33 m，距原目标 6.27 / 0.58 cm，零非地面接触。42,225 和 71,125 步物理重放误差均为 0。底盘离线回放 11,336 条命令，默认驱动转向限幅 0 次。与前一批六次回归分开统计。[验收记录](experiments/lightnav_transfer.md#附加批次的制动补偿结果)

结论限于仿真与隔离台架准备。未启动车辆，未改写硬件配置。下一步复核 23° 雷达近场低矮盲区、车体自遮挡与底盘几何标定，验证真实急停和制动响应。未放行实车地面行驶。

## 曲率余量与制动延迟（2026-12-21）

增加规划曲率与执行曲率上限、简化轨迹预检及雷达制动时延参数。默认驱动回放用 1.09 m⁻¹ 执行上限可消除虚拟转角截断。直接在旧路线上收紧执行上限会提前停车。基于 9 次尝试及地图预检，选择 0.94 和 0.99 m⁻¹ 规划，附加制动反应时间 80 ms。仿真、推理和硬件离线测试共 46 项通过。附加长程回归通过。详情见[逐轮迁移日志](experiments/lightnav_transfer.md)。

## 双路线长程回归（2026-12-21）

两条路线各运行正常和扰动种子 17、43。6 次到达，累计 144.29 m，实际对原始目标误差最大 9.21 cm，零非地面接触。314,550 步重放通过。控制周期内 37.0%–50.8% 融合模型，仍依赖路线与离线地图。仿真和推理 33 项、硬件控制器与轮式里程计离线 9 项测试通过。[验收日志](experiments/lightnav_transfer.md)记录运行目录的复现方法及失败数据。

限制实车迁移的首要问题为近场盲区与驱动几何不一致。硬件默认值离线回放 31,456 条中 14,458 条转角超限。下一步验证更保守的曲率包络，实测标定和独立急停仍需实车验证。未放行地面试验。

## 规划净空与视场试验（2026-12-21）

新增 22.19 m 厨房路线，种子 17 下完成长程和 51,075 步重放。33 项测试通过。当前 23° 雷达在 0.9 m 起步距离下漏检 5 cm 和 10 cm 箱体，后者发生碰撞。仅将射线下倾改为 33° 的独立仿真通过 9 项箱体试验。未修改支架与真实配置。正在核查双路线、多种子回归和驱动限幅。[试验记录](experiments/lightnav_transfer.md)

## 轨迹重定时与近场保护（2026-12-21）

完成按巡航速度重定时、弯道限速和点云短期记忆。两条正常路线模型参与控制的周期升至 58.14% 和 36.38%。28 项测试通过，重放注入定位失败、扫描丢失、推理中断均停稳。厨房扰动试验在 24.05 s 保护停车。正在加大规划净空复测，近场低障碍仍存在盲区。[失败定位与控制参数](experiments/lightnav_transfer.md)

## 长程迁移测试首轮（2026-12-21）

新增第二条 21.42 m 厨房路线、时序弧线拟合、编码器与点云地图定位及评分脚本。25 项测试通过，两路线零非地面接触，模型实际参与周期均低于 6%。另测近场低矮箱体发生漏检，硬件参数尚未标定。下一步重定时模型轨迹，保留历史回波，执行扰动和故障回归。详见[准入条件与逐轮记录](experiments/lightnav_transfer.md)。

## LightNav 本体输入与点云停车（2026-12-21）

现有推理进程已使用官方 `embodiment`，阿克曼类型、等效半径 0.35 m、高度 0.75 m 写入提示。1.52 m/s 和 3.142 rad/s 还决定反归一化尺度。检查点拒绝巡航速度 0.25 m/s 和该速度下的最大角速度 0.328 rad/s。保留速度先验，新增实时选项 `--vehicle-hint` 描述轴距、后轴最小转弯半径与前进限制。12 组固定画面更换底盘类型有 6 组改变动作编码，追加提示有 4 组改变，仍出现 5 组旋转标记。[固定输入对照](results/procthor_val2/20261221/embodiment.json)

新增实时选项 `--lidar-guard`，用模拟点云完成前进弧限速和停车，替换局部几何预检，保留物理接触检查。两个选项默认关闭。公寓中额外添加箱体和主动中断扫描分别触发停车，均未碰箱体。仿真与推理单测共 21 项通过。[操作说明](../hardware/chassis-cad/procthor_val2/README.md#vehicle-input)

8 帧、200 ms 最小间隔、路线监督和两个选项同时启用，细化距离估计后实驶 25.199 m，耗时 103.50 s，终点附近雷达触发停车，误差 2.92 cm，非地面接触 0 次，51,750 步物理重放位姿最大误差为 0。模型返回率 1.34 Hz，行驶中 53/136 轮融合模型航点，83 轮路线恢复。与首轮 1 cm 分档相比，细分至 1 mm 并将停车阈值从 8.0 cm 调至 8.1 cm 后，50 ms 切向加速度绝对峰值从 0.697 降至 0.298 m/s²，2 ms 峰值从 6.856 降至 1.277 m/s²。仅各跑一次，不能单独归因于几何提示。[全程数据](results/procthor_val2/20261221/guard.json)

下一步在相同路线、雷达设置和历史长度下单独切换几何提示，多次比较可执行航点比例。测试低矮和动态障碍物、近场盲区和停车误触发。已知路线与仿真位姿仍参与控制，点云未进入模型，也未实现自动绕行。

## LightNav 短历史与分段计时（2026-12-21）

在原有路线监督模式下，新增可选的 `--recent-frames 8` 和 `--request-interval-ms 200`，默认保留检查点的历史策略与 600 ms 最小请求间隔。8 帧实验跑完 25.221 m，终点误差 9.88 mm，非地面接触为 0，51,875 步重放通过。137 轮中首轮静止等待，后续 136 轮有 55 轮选中模型点，81 轮路线恢复。中位延迟从 1.10 s 降至 0.70 s，返回率 1.33 Hz。计时细分见[实测对照](results/procthor_val2/20261221/inference.json)。

4 帧与隔离加速依赖组合完成 177 轮，返回率 1.73 Hz，中位延迟 0.54 s，终点误差 10.32 mm。非地面接触为 0，51,875 步重放通过。行驶中 60/176 轮选中模型航点，低于 8 帧的 55/136 比例。两组各验证一次，仍低于 2 Hz 目标。下一步应在固定后端下重复多条路线，分离历史长度与算子加速的影响。

SlowFast 保留整段历史，先前所说的 64 帧配置不能当作缓存硬上限。短历史模式会重置相对时间和先前观测，可能损失跨房间语义线索。尚未验证无路线接管的独立导航能力。

## ProcTHOR 异步实时仿真（2026-12-21）

按[实时运行说明](../hardware/chassis-cad/procthor_val2/README.md)使用 `--realtime --route-supervised`。仿真 103.800 s，计时区间内墙钟 103.803 s，实际路径 25.224 m，终点误差 1.035 cm，非地面接触 0 次。GTK 收到 3,114 帧，平均 29.99 FPS，帧间隔 P95 41.6 ms。实时点云 9.42 Hz。随后向量化点云着色，11 帧逐像素一致，102 帧独立节拍测试 10.00 Hz，尚未在全程复测此优化。

首轮在终点前 12.2 cm 因固定 20 cm 预检触发受阻。改为在终点制动时检查剩余制动距离加 2 cm，最大 20 cm。中断推理测试在 2.5 s 触发制动，3.5 s 结束。模拟预检受阻测试也正常退出。9 项单元测试通过。全程 51,900 个物理步重放通过，采样关节位置最大误差为 0，速度与接触计数校验通过。

本次 90 轮，11 轮融合模型，70 轮路线恢复，9 轮模型停车后由路线接管。有效返回频率 0.87 Hz，仍低于 1 Hz 目标。下一步分别计时视觉预处理、模型前向和进程间传输，验证提高推理频率后的轨迹质量。仿真仍依赖场景位姿与已知路线。

## ProcTHOR 公寓连续跟踪（2026-12-20）

在 `971e995` 底盘上复现原控制器第 52 轮门口停车。使用 `live_apartment.py "$run" --headless --route-supervised` 和 LightNav-0.5 运行 169 轮，跨越整条 25.13 m 路线，仿真 103.90 s，终点误差 7.7 mm，无非地面接触。51,950 个物理步重放通过，采样关节位置最大误差为 0。控制器 4 项单元测试通过。28 轮融合模型，121 轮路线恢复，20 轮模型停车后路线接管。默认保留模型停车，单独测试在第 12 轮提前结束。详见[公寓实验记录](../hardware/chassis-cad/procthor_val2/README.md)。

已去掉分段制动，50 ms 实测切向加速度绝对峰值从 5.067 降至 0.281 m/s²。2 ms 差分峰值 1.895 m/s² 出现在 15.970 s，速度指令保持 0.25 m/s，两前轮各自与地面的接触点数均由 2 变为 1。下一步对照轮胎碰撞几何与接触求解参数，评估残余抖动，并区分模型等待与任务结束。该实验依赖已知路线和仿真位姿，尚未验证实时推理或纯视觉全程导航。

## ProcTHOR 公寓行驶诊断（2026-12-14）

MuJoCo 3.4.0 下保存了 25.13 m 公寓测试路线和第 52 轮停车样例。回放检查未发现非地面接触，右前轮距门框碰撞面约 0.259 m。诊断窗口同步显示车身位置、实际轨迹、控制指令、环境点云、速率及切向加速度。点云由同帧姿态射线投射获得。示例未跑完全程，门口纯转向预测与可行前进弧之间的适配仍待改进。[测试方案、数据和现场图](../hardware/chassis-cad/procthor_val2/README.md)

## MuJoCo 中的 LightNav 闭环（2026-12-14）

使用原生 `mujoco/ackermann_rover.xml`、Gemini RGB、局部目标提示和官方 LightNav-0.5（代码 `182f5b0`）运行了 10 轮，每轮输出 10 个局部 SE(2) 航点。控制器用阿克曼弧线和整车外接圆检查前方两个圆柱与侧方箱体，选点后通过转向和轮速执行器短距离跟踪。累计实际路径 1.215 m，终点距目标 0.139 m，各轮接触检查均未发现障碍物接触。仅在当前 MJCF 障碍物布置与本条路线测试。原生三维查看器可用 `view_lightnav_run.py rounds.jsonl` 复现每轮姿态和目标点，回放逐轮检查物理终点。

## Habitat 中的 3030 关节小车（2026-12-14）

在 Habitat-Sim 0.3.3 的 Gibson/Scioto 场景运行了 `hardware/chassis-cad/habitat_export/articulated_preview.py`。入口接收场景 GLB 路径，以 CAD 链接网格构造 URDF，复用实车项目的转向命令换算和指令限幅，按当前轴距、轮距更新两个转向关节与四个滚动关节。画面使用银灰色铝型材、深色轮胎及独立载荷材质。此次验证范围为桌面运动学预览。外观参数为估计值，轮胎接触动力学及实车色差仍待测量。

## 树莓派 4B 实车双轮台架验证（2026-12-05）

- 使用 USB-CAN（`pcan_usb`），`can0` 设为 1 Mbit/s。工程的 CANopen 驱动成功读取节点 1、2 的状态字，并完成使能、速度下发、归零和撤销使能。此前出现过 `BUS-OFF`，恢复接口后双向通信成功，长期稳定性待验证。
- 架空车轮，直接调用 CANopen 驱动。节点 1 取正、节点 2 取负，按工程换算的目标转速幅值从 20 rpm 开始，每 3 秒增加 5 rpm，至 60 rpm。操作员确认两轮均转动，并认为 60 rpm 档的表现符合预期。结束时两节点状态字均为 `0x0033`，目标均为零。
- 60 rpm 作为该车架空复测的参考目标，沿用树莓派配置中的电机上限。首次起转档位、轮端实际转速、前进方向和落地负载表现仍待测。此前同号 20 rpm 短测时虽有速度反馈，现场未见两轮转动。
- 手转右轮时节点 1 的速度反馈范围扩大，节点 2 未见变化。后续通过单轮起停确认节点与左右轮的映射，再验证 ROS `/drive` 控制链。

### CAN 与 PWM 时序复查

- CAN：1 Mbit/s 下分别对节点 1、2 各读取 40 次状态字，单次等待上限 50 ms。两侧均为 0/40 成功，接口在测试前后均为 `ERROR-PASSIVE`，错误计数 TX 81、RX 128。本轮无法计算有效往返延迟。需恢复通信后再测延迟分布。
- PWM：保持中位指令 1500 µs、周期 20 ms，通过 GPIO12 用户态轮询采样 3 秒。150 个周期的最小值、中位数、最大值分别为 19.953、20.000、20.016 ms；150 个高电平分别为 1451.9、1499.4、1500.7 µs。采样包含 Linux 调度误差，结束后已关闭 PWM。尚未测量控制指令到输出变化的延迟。
- 左右机械端点尚待标定，前向双轮配合左右满偏的 10 次循环尚未执行。

## 工程重命名与分层

- 项目名称已从单一“循迹仿真”调整为 `Ackermann Autonomy`，GitHub 仓库已重命名为
  `JLU-MCNS-MEC/ackermann-autonomy`，本地 `origin` 已同步更新。
- ROS 2 包已按职责改为 `ackermann_description`、`ackermann_autonomy`、
  `ackermann_hardware`、`ackermann_bringup` 和 `ackermann_simulation`。Gazebo world
  已从共享描述包移入仿真包，平台无关的控制边界位于 `ackermann_bringup`。
- 当前不拆成两个 GitHub 仓库。只有驱动需要独立版本/权限、被多个项目复用、受 SDK
  许可证约束或已有独立硬件在环测试时，再拆出硬件驱动仓库。详细边界见
  [`architecture.md`](architecture.md)。
- 当前 5 包在系统 Python 独立安装空间构建成功；全量 225 项测试通过，0 errors、
  0 failures、0 skipped。硬件包单元测试覆盖率 87%。

## Jetson 实车底盘驱动

- 新增纯 Python `ackermann_hardware` 包，将 Downloads 中的 Linux C++ 原型改为
  `rclpy + SocketCAN + PWM sysfs`。驱动订阅 `/drive`，发布 `/wheel/odometry`、
  `/joint_states` 和 `/diagnostics`，不发布 TF。
- DS20270C 当前使用厂家双轴内部速度协议，要求 `F0.1.002 = 1`、`F1.1.002 = 1`；
  默认 CAN ID 为 `0x601/0x581`、波特率建议先用 500 kbps。树莓派的 CANopen 实测见上节。
- `real_chassis.launch.py` 已连接既有安全控制边界与实车驱动。电机默认失能，需调用
  `/chassis_driver/enable`；300 ms 命令 watchdog 会令轮速归零并逐步回正。
- Python 性能满足当前 20–50 Hz 目标下发与反馈读取；电机速度硬实时闭环仍在
  DS20270C 内部完成。独立硬件急停、驱动心跳与 Jetson 实时调度仍是必要安全层。
- 本机完成构建、mock CAN/PWM 单元测试和 launch 契约验证；Jetson 上的实机包也已在
  RoboStack Jazzy 环境完成构建和 51 项硬件/bringup 测试。
- 2026-10-13 在真实 AGX Xavier 上完成硬件层验证：`mttcan` 模块存在但开机不加载；
  参考载板设备树已正确配置 CAN0 与 PWM pinmux，实测无需 Jetson-IO；`can0` 可配置到
  500 kbps 并进入 `ERROR-ACTIVE`；PWM 控制器 `32c0000.pwm` 对应 `pwmchip2` 与引脚 18，
  实测可输出 50 Hz 且权限满足免 sudo。同时确认开发板没有板载 CAN 收发器，必须外接
  3.3 V 收发器才能接总线。
- 新增 `ackermann-can` systemd 服务与一次性安装脚本，开机自动加载 `mttcan` 并配置接口，
  使 launch 不再需要 sudo；新增 `hardware_preflight` 自检工具与
  [`jetson_hardware_setup.md`](jetson_hardware_setup.md) 硬件参考文档；`setup_can0.sh`
  改为 root 感知并补齐模块预检、接口出现检查与收发器提示。
- 仍待台架验收：总线实际连通性、左右轮方向、舵机中位、负载反馈语义与实车里程计，
  不能标记为实车完成。
- 2026-10-14 已用 RoboStack 在现有 JetPack 上建立隔离的 Python 3.12 / ROS 2 Jazzy
  环境 `/home/huituo/robostack-test/env`，工程部署到
  `/home/huituo/robostack-test/ws`。实机四包构建成功，`hardware_preflight` 为 5/5：
  CAN `ERROR-ACTIVE`、TX/RX 错误计数均为 0，PWM 控制器及免 sudo 权限正常。尚未启动
  `chassis_driver` 或使能电机，车轮方向、舵机中位和负载反馈仍必须在离地台架验收。

## Xbox 手柄仿真控制

- 新增 `joy_to_ackermann`：左摇杆纵轴控制前后速度、横轴控制转角，默认按住 RB
  （button 5）才允许输出；松开 RB、手柄数据超过 250 ms 或报文布局错误都会发布停车。
- 新增 `joystick_sim.launch.py`，将手柄控制与 Nav2/循迹控制隔离，避免多个控制器同时
  发布。实测识别 `/dev/input/js0` 的 Xbox Series X Controller；等价手柄报文使车辆从
  原点移动到约 `(0.548, 0.100) m`，停止后速度和转角均自动归零。
- 驱动映射为“按住 RB + 左摇杆”：上下控制前进/倒车，左右控制转向。正常图形环境下
  运行 `ros2 launch ackermann_simulation joystick_sim.launch.py`；该入口不启动 Nav2，
  RViz 的目标点工具只显示标记，不会与手柄争抢控制权。
- 本机 NVIDIA 内核模块为 580.173.02、用户态库为 580.178.04，Gazebo GUI/Ogre2
  当前会崩溃。RViz 通过强制 Mesa 可正常显示；关闭渲染传感器后，Gazebo 物理服务器、
  手柄链路和 RViz 联调通过。重启本机使内核加载 580.178.04 后，再恢复 Gazebo GUI、
  GPU lidar 和相机的完整可视化验收。

### 2026-10-14 重启恢复点

1. 先运行 `nvidia-smi`，确认不再报告 driver/library version mismatch。
2. 进入 `/home/xqiao/Workspace/ackermann_ros2_ws`，执行
   `source /opt/ros/jazzy/setup.zsh && source install/setup.zsh`。
3. 连接 Xbox 手柄后执行
   `ros2 launch ackermann_simulation joystick_sim.launch.py`；按住 RB 并使用左摇杆驾驶。
4. 确认 Gazebo GUI、RViz、`/clock`、`/model/ackermann_car/odometry` 正常后，再恢复
   `indoor_semantic.launch.py use_rviz:=true enable_rgbd:=false` 的完整导航可视化测试。
5. Jetson 已部署到 `/home/huituo/robostack-test/ws`，重启本机不会影响远端部署；实车
   电机仍保持未使能，禁止跳过离地台架验收。

## 当前可视化会话与最新验收

- 已定位“空旷处路径绕远”：代价地图直线路径代价均为 0，主要原因是 RViz 精确目标
  朝向与 Ackermann 不能横移、不能原地转向的约束。新增 `/goal_pose_auto` 位置优先
  入口，自动选择前进或倒车到达朝向；原 `Nav2 Goal` 继续提供精确姿态任务。
- 在线侧向目标对比中，原路径约 2.592 m，新路径约 1.907 m，缩短约 26%；车辆
  27.56 s 实际到达，最终距离约 0.299 m。未放宽安全区，未虚假缩小 0.9 m 最小
  转弯半径。详情见
  [位置优先目标实验](experiments/position_goal_optimization.md)。
- 完整系统重启后，入口到中央通道的位置优先导航约 13.4 s 成功、0 恢复。3 包构建
  与 171 项测试通过，新模块覆盖率 87%。RViz 使用已安装的 `indoor_semantic.rviz`；
  内嵌 Image 显示在当前显卡驱动下会使 RViz 崩溃，已移除，视觉调试图继续由独立
  `rqt_image_view` 显示。
- 已新增目标条件端到端视觉导航 V0：Nav2 示范采集、OpenCV MLP 训练、影子推理、
  误差统计和实时图像叠加。它直接使用 RGB 与相对目标，不使用视觉点云生成控制。
- 第二批使用唯一老师 `/cmd_vel_smoothed`，5 个目标成功、0 恢复，采集 697 组；
  3 个影子目标全部由 Nav2 完成。离线 MAE 约 0.040 m/s、0.093 rad/s，但实时影子
  MAE 约 0.119 m/s、0.139 rad/s，未达到控制接管门槛，视觉没有底盘控制权。
- 当前 `visual_policy` 与 `rqt_image_view` 继续运行。调试图无路径时也持续刷新；用户
  可重新发送目标查看 `VISION/NAV2` 对比。原始数据和模型位于
  `artifacts/validation/20260910/visual_e2e/`，详情见
  [V0 实验记录](experiments/visual_navigation_v0.md)。
- 仿真、Gazebo GUI 和独立 RViz 继续运行；RGB-D 已开启，AMCL 已初始化。
  自动回归已结束，测试工具不会继续发送目标；用户可在 RViz 中手动设置新目标。
- 当前运行的是重新构建后的一体仿真、独立 RViz、视觉影子节点和 `rqt_image_view`；
  AMCL 已初始化，车辆停在中央通道目标附近。主 launch 会话日志位于最新 ROS 日志目录。
- 控制参数：室内巡航 0.35 m/s，数值静止阈值 1e-6 m/s；进展检查 0.2 m / 15 s，
  BT 动作确认超时 500 ms。所有安全区和 0.8 s 安全源超时保持不变。
- 新增 `navigation_regression`、固定路线和只读 `rgbd_audit`；桥与两个扫描投影节点
  在 `lidar_pipeline` 内采用进程内通信。`/drive` 与 `/scan/points` 各只有一个发布者，
  真值仍未用于导航。
- M0 已完成基线采集：21 次尝试、20 成功、1 次扫描/TF 时序失败，6 次恢复。
  中位 26.77 s、P95 77.43 s。它不是连续 20 次稳定性通过。
- M1 首轮质量失败已保留；新管线与可靠图像接收后，静止 120 s 匹配 1,658 组，
  运动 120 s 匹配 1,667 组，质量门槛通过。运动数据年龄 P95 62 ms；
  TF 无效只在缓冲区启动初期的前 13/14 帧，已计入统计。
- 新管线带相机负载的 5 个目标全部成功、0 恢复。录制中导航扫描约 9.99 Hz，
  最大帧间隔 0.3 s（旧管线约 7.26 Hz / 1 s）；仍不能称完全零缺帧。
- 相关两包构建通过，145 项测试通过。说明与结构化结果见
  [M0/M1 实验记录](experiments/multisensor_m0_m1.md)，复现见
  [多传感器验证操作说明](multisensor_validation.md)。
- 原始 bag、参数与完整采样已从临时目录迁到 `artifacts/validation/20260910/`，
  被 Git 忽略；只提交小型结果。该目录的 `bag_sha256.txt` 保存 bag 哈希。
- 下一步先做 M0-R：修复倒车线速度单独截断引起的曲率变化，继续排查剩余扫描缺帧，
  再跑新架构连续 20 次稳定性回归。然后推进 M2/M3 场景与视觉障碍融合。
  M1 只通过仿真配置/数据质量，不代表真实外参标定、自动识别或三维语义建图。

## 当前开发：100 平方米语义导航

- 后续多传感器路线已整理为
  [`multisensor_fusion_plan.md`](multisensor_fusion_plan.md)，并在主 TODO 中增加 M0–M10。
  推荐先 RGB-D 障碍/语义观测，再 RTAB-Map 旁路三维闭环；融合定位需独立消融验收。
  官方开源选型已核查；本机 RTX 4060 Ti 约 8 GB；当前激光点云缺逐点时间，
  不能直接标记 FAST-LIO/FAST-LIVO2 时序与去畸变已适配。尚未引入这些新依赖。

- 功能分支：`feature/semantic-navigation-100sqm`；完整清单见
  [`navigation_semantic_todo.md`](navigation_semantic_todo.md)。
- 新增 `indoor_navigation.launch.py`：10 × 10 m 场景、EKF、Slam Toolbox、独立
  `/scan_slam` 和 Nav2；真值只发 `/tf_ground_truth`，无静态 `map -> odom`。
- 导航控制已贯通 `/cmd_vel_safe -> /drive -> Gazebo`，Gazebo 命令桥改为单向。
- 构建 3 包通过；在线 SLAM 首两个导航目标实际成功，23.42 s 和 15.35 s。
  三圈闭环精度、20 次重复导航与自主探索仍待验收。
- 初次在线导航因 SLAM TF 时间滞后失败；启用 `restamp_tf` 后上述两目标通过。
- 后续 6 个倒车模式目标连续成功并保存地图与 pose graph；重启 AMCL 后 2 个目标
  成功（19.52 s、28.96 s）。RGB-D 10 组同步与采集时刻 TF 检查通过。
  详情见 [`experiments/indoor_navigation_baseline.md`](experiments/indoor_navigation_baseline.md)。
- 命名地标已记录入口、中央通道、办公桌旁，明确标记 `manual_pose` 来源；
  三个别名目标实际连续成功，49.52 s、43.12 s、30.71 s。未知、歧义、不可达与取消
  路径已运行验证；不能描述为自动视觉识别或三维语义建图。
- 一体启动：`ros2 launch ackermann_simulation indoor_semantic.launch.py`；
  用户仍需通过 `/initialpose` 或 RViz 给 AMCL 粗略初始位姿。
- 使用说明见 [`indoor_semantic_navigation.md`](indoor_semantic_navigation.md)。
  语义模块 35 项测试，覆盖率 95.15%；最终全量 88 项测试通过，0 errors、0 failures、
  0 skipped，3 包构建通过。
- 一体启动入口运行验证：提供初始位姿后 Nav2 激活，语义服务报告三个地标 ready。
  本轮仿真与导航测试进程已退出；RViz 桌面交互尚未实际验收。

下文为此前静态导航基线，运行状态应以最新实验记录为准。

本文是后续会话的首要上下文。详细 Sim2Real 方案见
[`sim2real_plan.md`](sim2real_plan.md)，静态导航数据见
[`experiments/static_navigation_baseline.md`](experiments/static_navigation_baseline.md)。

## 仓库状态

- 公共仓库：`JLU-MCNS-MEC/ackermann-autonomy`
- 默认分支：`main`
- 当前功能基线：`81a828f`，由 PR #10 合并
- PR #10：Sim2Real 控制边界、仿真 IMU、EKF 定位路径与诊断修复
- 保存本文前仿真、RViz、Nav2 和 EKF 进程均已退出

每次开始工作都应重新检查 Git 状态，不得假设工作区仍与本记录完全一致。

## 已完成并实际验证

1. Ackermann 小车 Gazebo 模型支持前进、倒车、制动和转向。
2. MID360 样式三维点云接入 Nav2 VoxelLayer，同时投影 `/scan_nav` 给
   Collision Monitor；RGB-D 点云默认关闭。
3. 静态地图 Nav2 使用 Smac Hybrid-A*、Regulated Pure Pursuit、
   Velocity Smoother 和 Collision Monitor，已有直线、偏置目标、已知障碍、未知障碍
   与大型复杂静态场景。
4. `/cmd_vel_safe` 可通过 `twist_to_ackermann` 转为 `/drive` 的
   `AckermannDriveStamped`。接口支持正反向、速度/转角限制、不可实现的原地旋转抑制，
   并在 0.25 秒命令超时后停车。
5. 仿真具有 100 Hz IMU。`robot_localization` 可融合轮式里程计和 IMU，输出
   `/odometry/filtered` 及 `odom -> base_footprint`；Gazebo 真值 TF 可隔离到
   `/tf_ground_truth`。
6. 导航诊断会通过 TF 将里程计位姿转换到规划路径坐标系后计算横向误差和目标距离。

最近一次完整回归结果：

- 构建：3 个包全部成功。
- 测试：46 项，0 errors、0 failures、0 skipped。
- 独立运行：IMU 约 90 Hz，EKF 约 29.4 Hz。
- 控制适配：输入 0.4 m/s、0.2 rad/s，输出 0.4 m/s、0.273 rad；断流后按时停车。
- Nav2 + EKF 短直线：成功，8.539 秒，1.253 米，最终目标距离 0.259 米，速度 RMSE
  0.01394 m/s，平均/最大横向误差 0.000020/0.000075 米，安全区未触发。

## 当前能力边界

- 当前只有实时三维点云，尚未完成三维 SLAM、闭环、持久地图或三维重建精度验收。
- EKF 使用的轮式里程计仍来自 Gazebo，接近理想值；尚未注入轮径误差、侧滑、编码器
  量化、IMU bias、时延和掉帧。
- EKF 导航测试中的 `map -> odom` 根据已知出生位姿静态设置。实车必须改由 AMCL 或
  Slam Toolbox localization 估计。
- `/drive` 是已经验证的数据接口，尚未接真实 CAN/串口驱动或 `ros2_control` hardware
  interface，也没有真实编码器和舵机反馈。
- ROS Collision Monitor 已存在，但不能代替独立硬件急停、驱动心跳和人工遥控抢占。
- 传感器全套频率测试曾在多个 Gazebo/RViz 实例并行时因资源竞争降频；不能将那次结果
  记为完整传感器性能通过。独立 IMU/EKF 链路已经通过。

## 下一阶段执行顺序

### 1. 二维 SLAM 与重定位

接入 Slam Toolbox，先完成在线建图，再保存地图和 pose graph，重启后使用
localization 模式发布 `map -> odom`。移除测试用静态 `map_to_odom` 后运行 Nav2。

验收条件：同一路线至少 3 圈有闭环；重启后能重定位；20 次固定目标统计成功率、ATE、
终点误差和恢复次数；正式 `/tf` 中不存在重复发布者。

### 2. 退化与故障注入

为轮式里程计增加左右轮比例误差、滑移、量化和延迟，为 IMU 增加 bias random walk，
为 MID360 增加随机丢点、整帧断流和时间偏移。用 `/tf_ground_truth` 计算 ATE/RPE，验证
传感器失联停车及恢复策略。

### 3. 实车底盘闭环

优先采用 ROS 2 Control Ackermann Steering Controller；若厂商只提供 SDK，则实现
订阅 `/drive`、发布轮式里程计和诊断的 CAN/串口节点。先做车轮离地台架，再进行
0.1 m/s 直线、定圆、八字和倒车标定。

### 4. MID360 三维建图

真实 MID360 使用 `livox_ros_driver2`，保留逐点时间戳并完成 LiDAR-IMU 外参、时间同步。
接 FAST-LIO2 做激光惯性里程计和点云地图；导航主 TF 稳定前，三维 SLAM 只在评估
命名空间运行。RGB-D 彩色地图后续接 RTAB-Map，不默认参与导航。

## 快速恢复命令

```bash
cd /home/xqiao/Workspace/ackermann_ros2_ws
source /opt/ros/jazzy/setup.zsh
colcon build --symlink-install --packages-select \
  ackermann_description \
  ackermann_autonomy \
  ackermann_hardware \
  ackermann_bringup \
  ackermann_simulation
source install/setup.zsh
```

运行带 Gazebo 和 RViz 的 EKF 静态导航：

```bash
ros2 launch ackermann_simulation \
  static_map_scenarios.launch.py \
  scenario:=straight use_ekf_localization:=true use_rviz:=true
```

单独检查 EKF：

```bash
ros2 launch ackermann_simulation ekf_localization_test.launch.py
ros2 topic hz /imu/data_raw
ros2 topic hz /odometry/filtered
ros2 run tf2_ros tf2_echo odom base_footprint
```

运行实车控制接口：

```bash
ros2 run ackermann_hardware setup_can0.sh can0 500000
ros2 launch ackermann_bringup real_chassis.launch.py
ros2 service call /chassis_driver/enable std_srvs/srv/SetBool '{data: true}'
```

回归测试：

```bash
colcon test --packages-select \
  ackermann_description \
  ackermann_autonomy \
  ackermann_hardware \
  ackermann_bringup \
  ackermann_simulation
colcon test-result --verbose
```

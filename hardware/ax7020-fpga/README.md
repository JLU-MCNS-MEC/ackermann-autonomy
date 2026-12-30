# AX7020 Zynq-7020 FPGA 硬件加速与外设扩展模块

本目录存放基于 **ALINX AX7020（XC7Z020CLG400-2）** 与开源 **openXC7** 工具链（Yosys + nextpnr-xilinx + prjxray）构建的 FPGA 工程、PS 端 Linux 采集程序及本机实时可视化工具。

## 目录结构

- `blink.v` / `probe.py` / `read_chain.py`：基础 PL 闪烁工程与 FT232H JTAG 链路探测脚本（ID：`0x23727093` + `0x4ba00477`）。
- `ps_pl_axi/`：PS7 `M_AXI_GP0`（`0x43C0_0000` @ 100 MHz）AXI3 通信基础验证工程。
- `cam_probe/`：J11 40-pin 双目 OV5640（AN5642）SCCB/I2C 硬件探测工程。
- `lidar_accel/`：**主工程（PS+PL 协同感知 + 1 路 CAN0 + 1 路硬件 PWM）**
  - `lidar_accel.v` / `lidar_accel.xdc` / `tb_lidar_accel.v`：
    - 两级流水线 3D ROI 点云滤波 + 左/中/右三扇区最近障碍物并行测距（`Fmax = 123.59 MHz`，PASS @ 100 MHz，3% LUT，0 DSP）；
    - 4 颗板载 PL LED 硬件距离告警条（`<0.5m` 快闪、`0.5~1m` 3 灯、`1~2m` 2 灯、`2~3.5m` 1 灯）；
    - 1 路 **PS7 硬核 CAN0**（EMIO → `J11 Pin3/4`）；
    - 1 路 **100 MHz 硬件 PWM**（10 ns 分辨率 → `J11 Pin5`，默认 50 Hz / 1.5 ms）。
  - `ps_lidar_app.c`：AX7020 Linux 端 Livox Mid-360s（UDP `56301`）→ FPGA 实时校验工具（15/15 帧与 ARM 软件参考 `EXACT` 一致）。
  - `ps_lidar_stream.c` + `web_viz.py`：921600 波特率双传感器融合实时推流与本机 Web 可视化（`http://127.0.0.1:8080`，Mid-360s 点云 ~8 FPS + 奥比中光 Gemini RGB ~3 FPS + 6 轴 3D ROI 滑块实时写 FPGA 寄存器）。
  - `can_pwm_test.c`：AX7020 Linux 端 PWM 频率/占空比配置与 PS7 CAN0 500 kbps 控制/回环自检工具。
  - `lidar_fpga_viz.png`：Mid-360s 实测 21,120 点处理前后对比效果图。

## J11 扩展口引脚分配（远离电源口的 40-pin）

| J11 管脚 | FPGA 引脚 | 信号名称 | 接法说明 |
| :--- | :---: | :--- | :--- |
| Pin 3 | `F17` | `CAN0_TX` | 接 3.3V CAN 收发器（如 SN65HVD230 / TJA1051T/3）`TXD` |
| Pin 4 | `F16` | `CAN0_RX` | 接 3.3V CAN 收发器 `RXD`（切勿直连 5V 电平） |
| Pin 5 | `F20` | `PWM_OUT` | 3.3V 硬件 PWM 输出（寄存器 `0x43C0_0038/3C`） |
| Pin 1 / 37 / 38 | — | `GND` | 公共地 |
| Pin 39 / 40 | — | `+3.3V` | 仅给 3.3V 逻辑/收发器供电 |

## 仿真与构建

```bash
# 运行 Verilog 单元测试
make -C hardware/ax7020-fpga test
make -C hardware/ax7020-fpga/ps_pl_axi sim
make -C hardware/ax7020-fpga/lidar_accel sim

# 构建 openXC7 比特流
make -C hardware/ax7020-fpga/lidar_accel
```

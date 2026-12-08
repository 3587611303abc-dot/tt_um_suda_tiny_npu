# TinyNPU-2x2 (`tt_um_suda_tiny_npu`)

面向边缘 AI 推理的 **2×2 INT8 脉动阵列矩阵乘加加速器 ASIC**，遵循 **Tiny Tapeout SkyWater 130nm (`sky130A`)** 流片规范构建，支持完整 **RTL → 仿真验证 → 综合 → 布局布线 → DRC/LVS/STA 签核 → 门级后仿真 → GDSII 版图** 闭环。

## 目录结构

- `src/`：全部可综合 Verilog-2001 RTL 模块与 Sky130 LibreLane/OpenLane 物理实现配置 (`config.json`)
  - `project.v`：Tiny Tapeout 标准顶层封装 `tt_um_suda_tiny_npu`
  - `npu_top.v`：寄存器堆、主控 FSM、并行输出多路选择器与子模块集成
  - `spi_slave.v`：单时钟域 2-FF 同步 SPI Mode 0 从机接口
  - `systolic_array_2x2.v`：2×2 输出驻留脉动阵列与波前偏斜馈送器
  - `pe_mac.v`：有符号 INT8×INT8 乘加与 20-bit 累加处理单元
  - `post_proc.v`：按列偏置、四舍五入算术右移量化、ReLU 与 INT8 饱和截断流水线
- `test/`：Cocotb 测试套件 (`test.py`, `tb.v`, `Makefile`，同时支持 RTL 与 Sky130 门级后仿真) 及纯 Verilog 自检平台 (`tb_standalone.v`)
- `docs/`：芯片架构规格说明书 (`architecture.md`) 与 Tiny Tapeout Datasheet 源文件 (`info.md`)
- `.github/workflows/`：GitHub Actions 自动化流片签核流水线（`gds.yaml` 含 GDS 构建 + Precheck + Sky130 门级仿真 + 3D 版图预览、`test.yaml`、`docs.yaml`）
- `info.yaml`：Tiny Tapeout 芯片元数据、源文件清单与 24 引脚定义

## 本地快速仿真

```powershell
iverilog -g2012 -Wall -o sim/tb_standalone.vvp src/pe_mac.v src/systolic_array_2x2.v src/post_proc.v src/spi_slave.v src/npu_top.v src/project.v test/tb_standalone.v
vvp sim/tb_standalone.vvp
```

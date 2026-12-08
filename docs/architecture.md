# TinyNPU-2x2 芯片架构与接口规格说明书

## 1. 模块概述

- **项目名称**：TinyNPU-2x2（轻量级边缘 AI 2×2 INT8 脉动阵列矩阵乘加加速器）
- **顶层模块名**：`tt_um_suda_tiny_npu`
- **目标工艺节点**：SkyWater 130nm 开源工艺（`sky130A` / `sky130_fd_sc_hd`）
- **目标面积规格**：Tiny Tapeout `2x2` tiles（约 `340 µm × 222 µm`）
- **目标主频**：50 MHz（`CLOCK_PERIOD = 20 ns`）
- **峰值算力**：4 MAC/cycle（200 MMAC/s = 400 MOPS @ 50 MHz）
- **核心特性**：
  1. **2×2 输出驻留（Output-Stationary）脉动阵列**：4 个带符号 INT8 乘加处理单元（PE），每个 PE 配备 20-bit 有符号累加器（支持最多 32 次以上跨分块累加而不溢出）；
  2. **分块矩阵乘法（Tiled GEMM）支持**：通过 `CTRL.ACC_CLEAR` 控制位支持单块清零计算或跨分块连续累加，可扩展计算任意维度 $M\times K \times K\times N$ 矩阵乘法；
  3. **资源复用型后处理流水线**：集成偏置相加（Per-Channel Bias）、可配置四舍五入算术右移量化（`SHIFT_AMT = 0..7` + `ROUND_EN`）、可选 ReLU 激活与 INT8 对称饱和截断（`[-128, +127]`），4 个输出元素时分复用一套后处理硬件，大幅节省面积并缩短关键路径；
  4. **单时钟域同步 SPI Mode 0 从机接口**：16-bit 统一帧格式（`RW + ADDR[3:0] + DATA[7:0]`），内部全部采用双触发器同步器与边沿检测消除跨时钟域（CDC）风险；
  5. **并行调试与状态观测接口**：支持通过外部引脚实时观测任意结果元素 `Y00..Y11` 或 20-bit 累加器低字节，并输出 `BUSY`、`DONE`、`SAT_FLAG`、`IRQ_N` 硬件指示信号。

## 2. 系统框图

```
                        +----------------------------------------------------------+
   ui_in[0] spi_sclk -->|                                                          |
   ui_in[1] spi_mosi -->|   spi_slave (Mode 0, 2-FF Sync)  ----> uio_out[0] MISO   |
   ui_in[2] spi_cs_n -->|           |  (reg_we, addr, wdata, rdata)                |
                        |           v                                              |
   ui_in[3] start_ext-->|   +--------------------------------------------------+   |
   ui_in[4] relu_pin -->|   |  npu_top: Register File + Control FSM (50 MHz)   |   |
                        |   +--------+--------------------------------+--------+   |
                        |            | A[2x2], B[2x2]                 | BIAS[0..1] |
                        |            v                                v            |
                        |   +-------------------------+    +-------------------+   |
                        |   |  systolic_array_2x2     |    |    post_proc      |   |
                        |   |  [PE00] ---> [PE01]     |    |  Bias + Round     |   |
                        |   |    |           |        |--->|  >>> Shift        |   |
                        |   |    v           v        |    |  ReLU + INT8 Sat  |   |
                        |   |  [PE10] ---> [PE11]     |    +---------+---------+   |
                        |   +-------------------------+              |             |
                        |                                            v             |
   ui_in[6:5] out_sel-->|   Output Mux (Y00..Y11 / ACC LSB) ---> uo_out[7:0]       |
   ui_in[7] debug_md -->|   Status Flags --------------------> uio_out[4:1]        |
                        +----------------------------------------------------------+
```

## 3. 引脚定义（Tiny Tapeout 标准 24 引脚接口）

| 端口 | 位宽 | 方向 | 信号名 | 功能说明 |
|---|---|---|---|---|
| `clk` | 1 | In | `clk` | 系统主时钟（50 MHz） |
| `rst_n` | 1 | In | `rst_n` | 同步低电平复位 |
| `ena` | 1 | In | `ena` | Tiny Tapeout 模块使能 |
| `ui_in[0]` | 1 | In | `spi_sclk` | SPI 时钟（Mode 0, CPOL=0, CPHA=0） |
| `ui_in[1]` | 1 | In | `spi_mosi` | SPI 主发从收数据线 |
| `ui_in[2]` | 1 | In | `spi_cs_n` | SPI 片选（低有效） |
| `ui_in[3]` | 1 | In | `start_ext` | 外部硬件启动脉冲（上升沿触发计算） |
| `ui_in[4]` | 1 | In | `relu_en_pin` | 硬件 ReLU 使能（与寄存器 `CTRL[1]` 取或） |
| `ui_in[6:5]` | 2 | In | `out_sel[1:0]` | 并行输出元素选择：`00=Y00, 01=Y01, 10=Y10, 11=Y11` |
| `ui_in[7]` | 1 | In | `debug_mode` | `0`: 输出量化后 INT8 `Y`；`1`: 输出原始累加器低 8 位 |
| `uo_out[7:0]` | 8 | Out | `data_out[7:0]` | 并行 8-bit 结果/调试数据输出 |
| `uio_out[0]` | 1 | Out | `spi_miso` | SPI 从发主收数据线（`uio_oe[0]=1`） |
| `uio_out[1]` | 1 | Out | `busy` | 计算忙标志（高有效，`uio_oe[1]=1`） |
| `uio_out[2]` | 1 | Out | `done` | 计算完成标志（高有效，`uio_oe[2]=1`） |
| `uio_out[3]` | 1 | Out | `sat_flag` | 后处理饱和截断标志（高有效，`uio_oe[3]=1`） |
| `uio_out[4]` | 1 | Out | `irq_n` | 完成中断请求（低有效，`irq_n = ~done`，`uio_oe[4]=1`） |
| `uio[7:5]` | 3 | Unused | - | 保留未用（`uio_oe[7:5]=0`） |

## 4. SPI 通信协议与寄存器映射

### 4.1 16-bit SPI 帧格式（MSB 优先，Mode 0）

| Bit[15] | Bit[14:12] | Bit[11:8] | Bit[7:0] |
|---|---|---|---|
| `RW` (`1`=写, `0`=读) | `3'b000` (保留) | `ADDR[3:0]` | 写操作：`WDATA[7:0]`（MOSI）<br>读操作：`RDATA[7:0]`（MISO） |

> 时钟要求：由于采用单时钟域 2-FF 同步器，建议 `f_sclk <= f_clk / 8`（例如 50 MHz 系统时钟下 `f_sclk <= 6.25 MHz`）。

### 4.2 寄存器映射表（`0x0 ~ 0xF`）

| 地址 | 名称 | 权限 | 复位值 | 位域定义 |
|---|---|---|---|---|
| `0x0` | `CTRL` | R/W | `0x40` | `[7]` `SOFT_RST`（写 1 软复位自清零）<br>`[6]` `ACC_CLEAR`（`1`=计算前清零累加器，`0`=跨分块累加）<br>`[5]` `ROUND_EN`（`1`=右移量化前四舍五入）<br>`[4:2]` `SHIFT_AMT[2:0]`（算术右移位数 `0..7`）<br>`[1]` `RELU_EN`（`1`=开启 ReLU）<br>`[0]` `START`（写 1 启动计算，自清零） |
| `0x1` | `STATUS` | RO | `0x10` | `[7:4]` `VERSION`（固定 `4'h1`）<br>`[3]` `ACC_VALID`<br>`[2]` `SAT_FLAG`<br>`[1]` `DONE`<br>`[0]` `BUSY` |
| `0x2` | `A00` | R/W | `0x00` | 矩阵 $A$ 元素 $A_{00}$（signed INT8） |
| `0x3` | `A01` | R/W | `0x00` | 矩阵 $A$ 元素 $A_{01}$（signed INT8） |
| `0x4` | `A10` | R/W | `0x00` | 矩阵 $A$ 元素 $A_{10}$（signed INT8） |
| `0x5` | `A11` | R/W | `0x00` | 矩阵 $A$ 元素 $A_{11}$（signed INT8） |
| `0x6` | `B00` | R/W | `0x00` | 矩阵 $B$ 元素 $B_{00}$（signed INT8） |
| `0x7` | `B01` | R/W | `0x00` | 矩阵 $B$ 元素 $B_{01}$（signed INT8） |
| `0x8` | `B10` | R/W | `0x00` | 矩阵 $B$ 元素 $B_{10}$（signed INT8） |
| `0x9` | `B11` | R/W | `0x00` | 矩阵 $B$ 元素 $B_{11}$（signed INT8） |
| `0xA` | `BIAS0` | R/W | `0x00` | 输出通道 0（列 0：$C_{00}, C_{10}$）偏置（signed INT8） |
| `0xB` | `BIAS1` | R/W | `0x00` | 输出通道 1（列 1：$C_{01}, C_{11}$）偏置（signed INT8） |
| `0xC` | `Y00` | RO | `0x00` | 量化输出元素 $Y_{00}$（signed INT8） |
| `0xD` | `Y01` | RO | `0x00` | 量化输出元素 $Y_{01}$（signed INT8） |
| `0xE` | `Y10` | RO | `0x00` | 量化输出元素 $Y_{10}$（signed INT8） |
| `0xF` | `Y11` | RO | `0x00` | 量化输出元素 $Y_{11}$（signed INT8） |

## 5. 脉动阵列计算与后处理时序（每 Tile 8 周期）

| 周期 | FSM 状态 | 阵列/流水线行为 |
|---|---|---|
| T0 | `S_CLEAR`（若 `ACC_CLEAR=1`） | 清零 4 个 PE 累加器与传递寄存器（若 `ACC_CLEAR=0` 则跳过此拍实现分块累加） |
| T1 | `S_RUN (step=0)` | 注入 `A00, B00`，`PE00` 计算 $A_{00}B_{00}$ |
| T2 | `S_RUN (step=1)` | 注入 `A01, A10, B10, B01`，`PE00` 完成 $C_{00}$，`PE01/PE10` 开始累加 |
| T3 | `S_RUN (step=2)` | 注入 `A11, B11`，`PE01` 完成 $C_{01}$，`PE10` 完成 $C_{10}$，`PE11` 开始累加 |
| T4 | `S_RUN (step=3)` | 注入 `0`，`PE11` 完成 $C_{11}$ |
| T5..T8 | `S_POST (step=0..3)` | 后处理单元依次将 $C_{00}, C_{01}, C_{10}, C_{11}$ 完成加偏置、舍入右移、ReLU 与 INT8 饱和截断并锁存至 `Y00..Y11` |
| T9 | `S_IDLE` | 置位 `DONE=1, BUSY=0, IRQ_N=0` |

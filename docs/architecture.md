# TinyNPU-Pro v2.0 (`tt_um_suda_tiny_npu`) 架构与指令集规格说明书

## 1. 芯片概览（由 V1 升级至 V2 可编程多算子边缘 AI 神经处理子系统 SoC）

- **项目名称**：TinyNPU-Pro v2.0（可编程多算子 2×2 INT8 边缘 AI 神经处理子系统）
- **顶层模块**：`tt_um_suda_tiny_npu`（硬件版本 `HW_VERSION = 2`，芯片标识 `CHIP_ID = 0xA2`）
- **目标工艺**：SkyWater 130nm 开源 PDK（`sky130A` / `sky130_fd_sc_hd`），`3x2` tiles（约 `508 µm × 225 µm`）
- **目标频率**：50 MHz（`CLOCK_PERIOD = 20 ns`，PE 内部采用 **2 级乘法-累加流水线** 消除 V1 极端慢角时序瓶颈）

### 相比 V1 的五大系统级升级
1. **2 级流水线化双模 2×2 计算阵列**：支持 **输出驻留脉动 GEMM**（含多 Tile 跨分块累加）与 **并行 Element-wise 哈达玛乘加**；
2. **4 种硬件算子模式（`OP_MODE[1:0]`）**：`00` GEMM、`01` Hadamard、`10` 2×2 MaxPool2d（含 Min 与 L1 能量）、`11` 2×2 AvgPool2d；
3. **4 种神经网络激活函数（`ACT_MODE[1:0]`）**：`00` Linear、`01` ReLU、`10` Leaky-ReLU (`x>>>2`)、`11` ReLU6-Quant (`clamp(x,0,64)`)；
4. **片上 8×16-bit 微程序定序器 + 双权重库（`B0`/`B1`）+ `Y→A` 片上张量回环**：单次 SPI 触发即可零外部干预、自主跑完完整两层量化神经网络推理（Layer 1 → Activation → Transpose → Layer 2 → Pooling → ArgMax 分类）；
5. **硬件 Profiling 与安全校验外设**：16-bit 硬件周期计数器（`PERF_CNT`）、输出张量硬件 **CRC-8 (`0x07`)** 引擎与实时 4 路 **ArgMax** 分类器。

## 2. 片上 16-bit 微程序指令集（NPU ISA）

| Opcode `[15:13]` | 助记符 | 周期 | 编码格式与语义 |
|---|---|---:|---|
| `3'b000` | `NOP` | 1 | 空操作，`PC <= PC + 1` |
| `3'b001` | `EXEC_OP` | 1~10 | `[12:11] OP_MODE`, `[10:9] ACT_MODE`, `[8] WBANK`, `[7] ACC_CLEAR`, `[6] ROUND_EN`, `[5:3] SHIFT_AMT`, `[2] BIAS_EN` |
| `3'b010` | `MOV_Y_TO_A` | 1 | 片上 Ping-Pong 张量回环：单周期将 `Y00..Y11` 直接拷贝至 `A00..A11` |
| `3'b011` | `CLEAR_ACC` | 2 | 清零全部 4 个 PE 累加器 |
| `3'b100` | `SWAP_A_TRANS` | 1 | 原地 2×2 矩阵转置（`A01 <-> A10`） |
| `3'b111` | `HALT` | 1 | 结束微程序，冻结 `PERF_CNT`，置位 `SEQ_DONE=1, DONE=1, IRQ_N=0` |

## 3. 32 寄存器扩展地址映射（16-bit SPI Mode 0：`[15] RW | [14:13] 00 | [12:8] ADDR[4:0] | [7:0] DATA[7:0]`）

| 地址 | 寄存器 | 权限 | 说明 |
|---|---|---|---|
| `0x00` | `CTRL` | R/W | `[7] SOFT_RST, [6] ACC_CLEAR, [5] ROUND_EN, [4:2] SHIFT_AMT, [1] RELU_EN, [0] START_SINGLE` |
| `0x01` | `STATUS` | RO | `[7:4] HW_VERSION (0x2), [3] ACC_VALID, [2] SAT_FLAG, [1] DONE, [0] BUSY` |
| `0x02` | `OP_CFG` | R/W | `[7] START_SEQ, [6] SEQ_DONE(RO), [5] WBANK_SEL, [4] BIAS_EN, [3:2] ACT_MODE, [1:0] OP_MODE` |
| `0x03` | `SEQ_STATUS` | RO | `[7:5] PC_CUR, [4:2] IMEM_WPTR, [1] SEQ_DONE, [0] SEQ_BUSY` |
| `0x04..0x07` | `A00..A11` | R/W | 输入矩阵 $A$（Signed INT8） |
| `0x08..0x0B` | `B0_00..B0_11` | R/W | 权重库 0（Weight Bank 0，Signed INT8） |
| `0x0C..0x0D` | `BIAS0..1` | R/W | 列通道偏置（Signed INT8） |
| `0x0E..0x11` | `Y00..Y11` | RO | 量化/池化输出张量（Signed INT8） |
| `0x12..0x13` | `PERF_LO/HI` | RO | 16-bit 硬件时钟周期性能计数器 |
| `0x14` | `CRC8_OUT` | RO | 输出张量 `{Y00,Y01,Y10,Y11}` 硬件 CRC-8 (`0x07`) 校验码 |
| `0x15` | `ARGMAX_STAT` | RO | `[7:6] Y_ARGMAX, [5:4] POOL_ARGMAX, [3:0] EXEC_COUNT` |
| `0x16..0x18` | `IMEM_WPTR/WLO/WHI` | R/W | 8×16-bit 片上指令存储编程口（写 `WHI` 自动提交并自增指针） |
| `0x19..0x1C` | `B1_00..B1_11` | R/W | 权重库 1（Weight Bank 1，用于 Layer 2 自主推理） |
| `0x1D..0x1E` | `POOL_MAX/AVG` | RO | 空间 2×2 MaxPool 与 AvgPool 结果锁存 |
| `0x1F` | `CHIP_ID` | RO | 固定芯片标识 `0xA2` |

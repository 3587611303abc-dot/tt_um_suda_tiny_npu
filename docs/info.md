<!---
Tiny Tapeout Project Datasheet Source — TinyNPU-Pro v2.0
-->

## How it works

**TinyNPU-Pro v2.0** (`tt_um_suda_tiny_npu`) is a programmable multi-operator edge-AI Neural Processing Unit (NPU) SoC designed for **SkyWater 130nm (`sky130A`)** silicon tapeout. Upgraded from a single-op systolic MAC (v1.0) into a complete autonomous inference subsystem, it integrates:

1. **2-Stage Pipelined Dual-Mode 2x2 INT8 Array (`pe_mac.v`, `systolic_array_2x2.v`)**:
   - Inserts a pipeline register between the 8x8 signed multiplier and 20-bit signed accumulator inside each PE, cutting the critical path nearly in half to achieve **0 Setup & 0 Hold violations across all 9 Sky130 PVT corners at 50 MHz**.
   - Supports both **2x2 Output-Stationary Systolic GEMM** (with multi-tile `ACC_CLEAR=0` accumulation) and **Parallel Element-Wise Hadamard MAC** (`OP_MODE=01`).
2. **4-Mode Neural Activation & Rounding Quantization Pipeline (`post_proc.v`)**:
   - Shared 4-cycle post-processor supporting optional per-channel bias (`BIAS0`/`BIAS1`), round-half-up arithmetic right-shift (`SHIFT_AMT=0..7`), symmetric INT8 saturation clamp (`[-128, +127]`), and 4 activation functions: **Linear**, **ReLU**, **Leaky-ReLU (`x>>>2`)**, and **ReLU6-Quant (`clamp(x,0,64)`)**.
3. **2x2 Spatial Pooling & Real-Time ArgMax Classifier (`pool_argmax_unit.v`)**:
   - Hardware **MaxPool2d**, **AvgPool2d**, minimum value, mean L1 feature energy, and 4-way signed **ArgMax** classification index.
4. **On-Chip 8x16-bit Programmable Micro-Sequencer & Dual Weight Banks (`npu_top.v`)**:
   - 6-instruction custom NPU ISA (`NOP`, `EXEC_OP`, `MOV_Y_TO_A`, `CLEAR_ACC`, `SWAP_A_TRANS`, `HALT`) paired with **Dual Weight Banks (`B0`/`B1`)** and 1-cycle on-chip **Y->A Ping-Pong tensor feedback**, enabling autonomous multi-layer neural network execution (Layer 1 -> Activation -> Transpose -> Layer 2 -> Pooling -> ArgMax) from a single SPI trigger.
5. **Hardware Performance Profiler & CRC-8 Integrity Engine (`crc8_unit.v`)**:
   - Built-in **16-bit cycle counter** (`PERF_LO/HI`) and combinational **CRC-8 (poly `0x07`)** over `{Y00, Y01, Y10, Y11}`.
6. **Single-Clock-Domain 32-Register SPI Mode 0 Slave (`spi_slave.v`)**:
   - 16-bit unified frame `[15] RW | [14:13] 00 | [12:8] ADDR[4:0] | [7:0] DATA[7:0]`, fully 2-FF synchronized into the 50 MHz clock domain.

## How to test

1. Apply a 50 MHz clock (`clk`) and pulse `rst_n = 0` for 10 cycles, then release (`rst_n = 1`).
2. Read `STATUS` (`0x01`) -> `0x20` (HW Version 2) and `CHIP_ID` (`0x1F`) -> `0xA2`.
3. Load input matrix `A` (`0x04..0x07`), Weight Bank 0 (`0x08..0x0B`), Weight Bank 1 (`0x19..0x1C`), and channel biases (`0x0C..0x0D`).
4. Either run single operations via `OP_CFG` (`0x02`) + `CTRL` (`0x00`), OR load up to 8 micro-instructions via `IMEM_WPTR/WLO/WHI` (`0x16..0x18`) and write `0x80` to `OP_CFG` to execute an autonomous 2-layer neural network.
5. Wait for `DONE` (`uio[2]=1`, `IRQ_N=0`), then inspect `Y00..Y11` (`0x0E..0x11`), `POOL_MAX/AVG` (`0x1D..0x1E`), `ARGMAX_STAT` (`0x15`), `CRC8_OUT` (`0x14`), and `PERF_CNT` (`0x12..0x13`).

## External hardware

No external hardware is required; any SPI host MCU (e.g., Tiny Tapeout RP2040 demo board) can program and query the NPU, while `uo[7:0]` provides live parallel observation of quantized outputs, accumulator LSBs, CRC-8, or performance counter bits.

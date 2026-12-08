<!---
This file is used to generate the Tiny Tapeout project datasheet.
-->

## How it works

**TinyNPU-2x2** (`tt_um_suda_tiny_npu`) is a compact edge-AI digital ASIC accelerator built around a **2x2 output-stationary signed INT8 systolic array** with a single-clock-domain **SPI Mode 0** control interface and a shared quantization/activation post-processing pipeline.

### Architecture Highlights

1. **2x2 Output-Stationary Systolic Array (`systolic_array_2x2.v`, `pe_mac.v`)**:
   - Contains 4 signed INT8 MAC Processing Elements (`PE00`, `PE01`, `PE10`, `PE11`), each with a 20-bit signed accumulator to avoid intermediate overflow across tiled matrix multiplications.
   - A built-in wavefront skew feeder streams matrix `A` left-to-right and matrix `B` top-to-bottom over 4 clock cycles.
   - Peak compute throughput is **4 MAC/cycle** (**200 MMAC/s = 400 MOPS @ 50 MHz**).
2. **Tiled GEMM Support**:
   - Setting `CTRL[6] (ACC_CLEAR) = 0` preserves PE accumulators across consecutive 2x2 tiles, enabling arbitrarily large `M x K * K x N` matrix multiplications in software-scheduled tiles.
3. **Shared Post-Processing Pipeline (`post_proc.v`)**:
   - Sequentially processes `C00..C11` over 4 clock cycles to reduce silicon area by ~75% compared to 4 parallel post-processors:
     - Adds signed 8-bit per-channel bias (`BIAS0` for column 0, `BIAS1` for column 1);
     - Optional round-half-up + arithmetic right-shift quantization (`SHIFT_AMT = 0..7`);
     - Optional ReLU activation (`max(0, x)`);
     - Symmetric INT8 saturating clamp (`[-128, +127]`) with sticky `SAT_FLAG`.
4. **Synchronized SPI Mode 0 Slave (`spi_slave.v`)**:
   - Uses a unified 16-bit frame: `[15]=RW (1=Write, 0=Read), [14:12]=000, [11:8]=ADDR[3:0], [7:0]=DATA[7:0]`.
   - All SPI inputs pass through 2-FF synchronizers in the 50 MHz system clock domain (zero CDC timing hazards).

### Register Map (`0x0` - `0xF`)

- `0x0` `CTRL` (R/W, reset `0x40`): `[7] SOFT_RST`, `[6] ACC_CLEAR`, `[5] ROUND_EN`, `[4:2] SHIFT_AMT`, `[1] RELU_EN`, `[0] START`
- `0x1` `STATUS` (RO, reset `0x10`): `[7:4] VERSION (0x1)`, `[3] ACC_VALID`, `[2] SAT_FLAG`, `[1] DONE`, `[0] BUSY`
- `0x2`–`0x5`: `A00, A01, A10, A11` (INT8)
- `0x6`–`0x9`: `B00, B01, B10, B11` (INT8)
- `0xA`–`0xB`: `BIAS0, BIAS1` (INT8 per-column bias)
- `0xC`–`0xF`: `Y00, Y01, Y10, Y11` (quantized INT8 outputs)

## How to test

1. Apply a 50 MHz clock (`clk`) and assert active-low reset (`rst_n = 0`) for at least 10 cycles, then release (`rst_n = 1`).
2. Read `STATUS` (`0x1`) via SPI Mode 0 (16-bit frame `0x0100`); verify response is `0x10` (hardware version `1`).
3. Write signed INT8 matrices `A` (`0x2..0x5`), `B` (`0x6..0x9`), and biases (`0xA..0xB`).
4. Write `CTRL` (`0x0`) with `START=1` (e.g., `0x41` for linear matmul, or `0x6D` for `ACC_CLEAR=1, ROUND_EN=1, SHIFT_AMT=3, START=1`). Alternatively pulse `START_EXT` (`ui[3]`).
5. Wait until `DONE` (`uio[2]`) goes high (`IRQ_N` goes low, takes 9 clock cycles total).
6. Read quantized results `Y00..Y11` via SPI (`0xC..0xF`) or observe them directly on `uo[7:0]` by selecting `OUT_SEL[1:0]` (`ui[6:5]`). Set `DEBUG_MODE=1` (`ui[7]`) to inspect the lower 8 bits of raw 20-bit accumulators.

## External hardware

No special external hardware is required. Any SPI host microcontroller (e.g., RP2040 on the Tiny Tapeout demo board, Arduino, or Raspberry Pi) can configure and read back results over `SPI_SCLK`, `SPI_MOSI`, `SPI_CS_N`, and `SPI_MISO`, while `uo[7:0]` can optionally drive LEDs or a 7-segment/logic analyzer display.

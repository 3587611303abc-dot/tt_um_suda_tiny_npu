# SPDX-FileCopyrightText: © 2026 Soochow University IC Engineering Course Project
# SPDX-License-Identifier: Apache-2.0

import random
import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

# Extended 5-bit register addresses (0x00..0x1F)
ADDR_CTRL        = 0x00
ADDR_STATUS      = 0x01
ADDR_OP_CFG      = 0x02
ADDR_SEQ_STATUS  = 0x03
ADDR_A00         = 0x04
ADDR_A01         = 0x05
ADDR_A10         = 0x06
ADDR_A11         = 0x07
ADDR_B0_00       = 0x08
ADDR_B0_01       = 0x09
ADDR_B0_10       = 0x0A
ADDR_B0_11       = 0x0B
ADDR_BIAS0       = 0x0C
ADDR_BIAS1       = 0x0D
ADDR_Y00         = 0x0E
ADDR_Y01         = 0x0F
ADDR_Y10         = 0x10
ADDR_Y11         = 0x11
ADDR_PERF_LO     = 0x12
ADDR_PERF_HI     = 0x13
ADDR_CRC8        = 0x14
ADDR_ARGMAX_STAT = 0x15
ADDR_IMEM_WPTR   = 0x16
ADDR_IMEM_WLO    = 0x17
ADDR_IMEM_WHI    = 0x18
ADDR_B1_00       = 0x19
ADDR_B1_01       = 0x1A
ADDR_B1_10       = 0x1B
ADDR_B1_11       = 0x1C
ADDR_POOL_MAX    = 0x1D
ADDR_POOL_AVG    = 0x1E
ADDR_CHIP_ID     = 0x1F

# ISA Opcodes
OPC_NOP          = 0
OPC_EXEC_OP      = 1
OPC_MOV_Y_TO_A   = 2
OPC_CLEAR_ACC    = 3
OPC_SWAP_A_TRANS = 4
OPC_HALT         = 7

# OP_MODE & ACT_MODE
OP_GEMM     = 0
OP_HADAMARD = 1
OP_MAXPOOL  = 2
OP_AVGPOOL  = 3

ACT_LINEAR    = 0
ACT_RELU      = 1
ACT_LEAKYRELU = 2
ACT_RELU6     = 3


def to_u8(val: int) -> int:
    return val & 0xFF


def to_s8(val: int) -> int:
    val &= 0xFF
    return val - 256 if val >= 128 else val


def encode_exec(op_mode=0, act_mode=0, wbank=0, acc_clear=1, round_en=0, shift_amt=0, bias_en=1) -> int:
    return (
        (OPC_EXEC_OP << 13)
        | ((op_mode & 3) << 11)
        | ((act_mode & 3) << 9)
        | ((wbank & 1) << 8)
        | ((acc_clear & 1) << 7)
        | ((round_en & 1) << 6)
        | ((shift_amt & 7) << 3)
        | ((bias_en & 1) << 2)
    )


def encode_simple(opc: int) -> int:
    return (opc & 7) << 13


def golden_crc8(y_flat) -> int:
    c = 0
    for byte in y_flat:
        b = byte & 0xFF
        for bit in range(7, -1, -1):
            inb = (b >> bit) & 1
            if ((c >> 7) & 1) ^ inb:
                c = ((c << 1) & 0xFF) ^ 0x07
            else:
                c = (c << 1) & 0xFF
    return c


def golden_postproc(acc: int, bias: int, bias_en: int, shift_amt: int, round_en: int, act_mode: int):
    val = acc + (bias if bias_en else 0)
    if round_en and shift_amt > 0:
        val += 1 << (shift_amt - 1)
    val = val >> shift_amt
    if act_mode == ACT_RELU:
        if val < 0:
            val = 0
    elif act_mode == ACT_LEAKYRELU:
        if val < 0:
            val = val >> 2
    elif act_mode == ACT_RELU6:
        if val < 0:
            val = 0
        elif val > 64:
            val = 64
    sat = 0
    if val > 127:
        val = 127
        sat = 1
    elif val < -128:
        val = -128
        sat = 1
    return val, sat


def golden_compute(A, B, op_mode=OP_GEMM, bias=(0, 0), bias_en=1, shift_amt=0, round_en=0, act_mode=ACT_LINEAR, prev_acc=None):
    acc = [[0, 0], [0, 0]] if prev_acc is None else [row[:] for row in prev_acc]
    if op_mode == OP_GEMM:
        for r in range(2):
            for c in range(2):
                acc[r][c] += A[r][0] * B[0][c] + A[r][1] * B[1][c]
    elif op_mode == OP_HADAMARD:
        for r in range(2):
            for c in range(2):
                acc[r][c] += A[r][c] * B[r][c]
    Y = [[0, 0], [0, 0]]
    any_sat = 0
    for r in range(2):
        for c in range(2):
            yv, sv = golden_postproc(acc[r][c], bias[c], bias_en, shift_amt, round_en, act_mode)
            Y[r][c] = yv
            any_sat |= sv
    return Y, acc, any_sat


def golden_pool(A):
    vals = [A[0][0], A[0][1], A[1][0], A[1][1]]
    mx = vals[0]
    argmax = 0
    for i in range(1, 4):
        if vals[i] > mx:
            mx = vals[i]
            argmax = i
    mn = min(vals)
    avg = sum(vals) >> 2
    l1 = sum(abs(v) for v in vals) >> 2
    if l1 > 255:
        l1 = 255
    return mx, argmax, mn, avg, l1


def pack_ui(sclk=0, mosi=0, cs_n=1, start_ext=0, relu_pin=0, out_sel=0, debug_mode=0) -> int:
    return (
        ((sclk & 1) << 0)
        | ((mosi & 1) << 1)
        | ((cs_n & 1) << 2)
        | ((start_ext & 1) << 3)
        | ((relu_pin & 1) << 4)
        | ((out_sel & 3) << 5)
        | ((debug_mode & 1) << 7)
    )


class NpuProDriver:
    def __init__(self, dut):
        self.dut = dut
        self.relu_pin = 0
        self.out_sel = 0
        self.debug_mode = 0
        self.start_ext = 0

    def _drive_ui(self, sclk=0, mosi=0, cs_n=1):
        self.dut.ui_in.value = pack_ui(
            sclk=sclk, mosi=mosi, cs_n=cs_n,
            start_ext=self.start_ext, relu_pin=self.relu_pin,
            out_sel=self.out_sel, debug_mode=self.debug_mode,
        )

    async def reset(self):
        self.dut.ena.value = 1
        self.dut.uio_in.value = 0
        self.relu_pin = 0
        self.out_sel = 0
        self.debug_mode = 0
        self.start_ext = 0
        self._drive_ui(0, 0, 1)
        self.dut.rst_n.value = 0
        await ClockCycles(self.dut.clk, 10)
        self.dut.rst_n.value = 1
        await ClockCycles(self.dut.clk, 4)

    async def spi_transfer(self, frame16: int) -> int:
        rx = 0
        self._drive_ui(0, 0, 0)
        await ClockCycles(self.dut.clk, 4)
        for i in range(15, -1, -1):
            bit_out = (frame16 >> i) & 1
            self._drive_ui(0, bit_out, 0)
            await ClockCycles(self.dut.clk, 4)
            self._drive_ui(1, bit_out, 0)
            await ClockCycles(self.dut.clk, 4)
            miso = (int(self.dut.uio_out.value) >> 0) & 1
            rx = (rx << 1) | miso
        self._drive_ui(0, 0, 0)
        await ClockCycles(self.dut.clk, 4)
        self._drive_ui(0, 0, 1)
        await ClockCycles(self.dut.clk, 4)
        return rx & 0xFF

    async def write_reg(self, addr: int, data: int):
        frame = (1 << 15) | ((addr & 0x1F) << 8) | (data & 0xFF)
        await self.spi_transfer(frame)

    async def read_reg(self, addr: int) -> int:
        frame = (0 << 15) | ((addr & 0x1F) << 8)
        return await self.spi_transfer(frame)

    async def load_A(self, A):
        await self.write_reg(ADDR_A00, to_u8(A[0][0]))
        await self.write_reg(ADDR_A01, to_u8(A[0][1]))
        await self.write_reg(ADDR_A10, to_u8(A[1][0]))
        await self.write_reg(ADDR_A11, to_u8(A[1][1]))

    async def load_B0(self, B):
        await self.write_reg(ADDR_B0_00, to_u8(B[0][0]))
        await self.write_reg(ADDR_B0_01, to_u8(B[0][1]))
        await self.write_reg(ADDR_B0_10, to_u8(B[1][0]))
        await self.write_reg(ADDR_B0_11, to_u8(B[1][1]))

    async def load_B1(self, B):
        await self.write_reg(ADDR_B1_00, to_u8(B[0][0]))
        await self.write_reg(ADDR_B1_01, to_u8(B[0][1]))
        await self.write_reg(ADDR_B1_10, to_u8(B[1][0]))
        await self.write_reg(ADDR_B1_11, to_u8(B[1][1]))

    async def load_bias(self, bias):
        await self.write_reg(ADDR_BIAS0, to_u8(bias[0]))
        await self.write_reg(ADDR_BIAS1, to_u8(bias[1]))

    async def load_program(self, instrs):
        await self.write_reg(ADDR_IMEM_WPTR, 0)
        for ins in instrs:
            await self.write_reg(ADDR_IMEM_WLO, ins & 0xFF)
            await self.write_reg(ADDR_IMEM_WHI, (ins >> 8) & 0xFF)

    async def run_single(self, op_mode=OP_GEMM, act_mode=ACT_LINEAR, wbank=0, bias_en=1, acc_clear=1, round_en=0, shift_amt=0):
        op_cfg = ((wbank & 1) << 5) | ((bias_en & 1) << 4) | ((act_mode & 3) << 2) | (op_mode & 3)
        await self.write_reg(ADDR_OP_CFG, op_cfg)
        ctrl = ((acc_clear & 1) << 6) | ((round_en & 1) << 5) | ((shift_amt & 7) << 2) | 1
        await self.write_reg(ADDR_CTRL, ctrl)
        await ClockCycles(self.dut.clk, 25)

    async def run_sequencer(self, wait_cycles=80):
        await self.write_reg(ADDR_OP_CFG, 0x80)
        await ClockCycles(self.dut.clk, wait_cycles)

    async def read_Y(self):
        return [
            [to_s8(await self.read_reg(ADDR_Y00)), to_s8(await self.read_reg(ADDR_Y01))],
            [to_s8(await self.read_reg(ADDR_Y10)), to_s8(await self.read_reg(ADDR_Y11))],
        ]


@cocotb.test()
async def test_tinynpu_pro_v2_full_suite(dut):
    """End-to-end verification of TinyNPU-Pro v2.0 (RTL & Sky130 Gate-Level compatible)."""
    clock = Clock(dut.clk, 20, unit="ns")  # 50 MHz
    cocotb.start_soon(clock.start())

    drv = NpuProDriver(dut)
    await drv.reset()

    # 1. Identity, Version=2, CHIP_ID=0xA2, uio_oe=0x1F
    assert int(dut.uio_oe.value) == 0x1F
    assert await drv.read_reg(ADDR_STATUS) == 0x20
    assert await drv.read_reg(ADDR_CHIP_ID) == 0xA2

    # 2. Pipelined Systolic GEMM + CRC-8 + ArgMax + Perf Counter
    A = [[1, 2], [3, 4]]
    B0 = [[5, 6], [7, 8]]
    await drv.load_A(A)
    await drv.load_B0(B0)
    await drv.load_bias((0, 0))
    await drv.run_single(op_mode=OP_GEMM, act_mode=ACT_LINEAR)
    Y = await drv.read_Y()
    exp_Y, _, _ = golden_compute(A, B0, op_mode=OP_GEMM)
    assert Y == exp_Y, f"GEMM mismatch: {Y} vs {exp_Y}"
    exp_crc = golden_crc8([19, 22, 43, 50])
    assert await drv.read_reg(ADDR_CRC8) == exp_crc
    argmax_stat = await drv.read_reg(ADDR_ARGMAX_STAT)
    assert ((argmax_stat >> 6) & 3) == 3  # Y11=50 is max -> index 3
    perf = (await drv.read_reg(ADDR_PERF_HI) << 8) | await drv.read_reg(ADDR_PERF_LO)
    assert perf == 10, f"Expected 10 cycles for pipelined GEMM (1 CLR + 5 RUN + 4 POST), got {perf}"

    # 3. Element-wise Hadamard MAC (OP_MODE=01) + Dual Weight Bank 1
    B1 = [[4, -3], [2, -5]]
    await drv.load_B1(B1)
    await drv.run_single(op_mode=OP_HADAMARD, act_mode=ACT_LINEAR, wbank=1, bias_en=0)
    Y_had = await drv.read_Y()
    exp_had, _, _ = golden_compute(A, B1, op_mode=OP_HADAMARD, bias_en=0)
    assert Y_had == exp_had, f"Hadamard mismatch: {Y_had} vs {exp_had}"

    # 4. All 4 Activation Modes (Linear, ReLU, LeakyReLU, ReLU6-Clamp64)
    A_act = [[-16, 20], [10, -8]]
    B_act = [[4, 0], [0, 4]]  # diagonal *4 -> [[-64, 80], [40, -32]]
    await drv.load_A(A_act)
    await drv.load_B0(B_act)
    for act_m in [ACT_LINEAR, ACT_RELU, ACT_LEAKYRELU, ACT_RELU6]:
        await drv.run_single(op_mode=OP_GEMM, act_mode=act_m, wbank=0, bias_en=0)
        Y_a = await drv.read_Y()
        exp_a, _, _ = golden_compute(A_act, B_act, op_mode=OP_GEMM, bias_en=0, act_mode=act_m)
        assert Y_a == exp_a, f"Act mode {act_m} mismatch: {Y_a} vs {exp_a}"

    # 5. Spatial 2x2 MaxPool2d & AvgPool2d + L1 energy
    A_pool = [[-12, 44], [28, -4]]
    await drv.load_A(A_pool)
    mx, amx, mn, avg, l1 = golden_pool(A_pool)
    await drv.run_single(op_mode=OP_MAXPOOL)
    assert to_s8(await drv.read_reg(ADDR_POOL_MAX)) == mx
    assert to_s8(await drv.read_reg(ADDR_Y00)) == mx
    assert (await drv.read_reg(ADDR_Y01)) == amx
    assert to_s8(await drv.read_reg(ADDR_Y10)) == mn
    assert (await drv.read_reg(ADDR_Y11)) == l1

    await drv.run_single(op_mode=OP_AVGPOOL)
    assert to_s8(await drv.read_reg(ADDR_POOL_AVG)) == avg
    assert to_s8(await drv.read_reg(ADDR_Y00)) == avg

    # 6. AUTONOMOUS 2-LAYER NEURAL NETWORK VIA ON-CHIP MICRO-SEQUENCER!
    #   PC=0: Layer 1 GEMM (Bank 0, Bias, Shift=2, Round=1, LeakyReLU)
    #   PC=1: MOV_Y_TO_A (on-chip ping-pong feedback!)
    #   PC=2: SWAP_A_TRANS (in-place 2x2 transpose!)
    #   PC=3: Layer 2 GEMM (Bank 1, Bias, Shift=1, Round=1, ReLU)
    #   PC=4: MOV_Y_TO_A
    #   PC=5: MaxPool2d classifier head
    #   PC=6: HALT
    A_nn = [[12, -8], [6, 10]]
    W0   = [[3, -4], [2, 5]]
    W1   = [[2, 1], [-1, 3]]
    bias_nn = (4, -6)
    await drv.load_A(A_nn)
    await drv.load_B0(W0)
    await drv.load_B1(W1)
    await drv.load_bias(bias_nn)

    prog = [
        encode_exec(OP_GEMM, ACT_LEAKYRELU, wbank=0, acc_clear=1, round_en=1, shift_amt=2, bias_en=1),
        encode_simple(OPC_MOV_Y_TO_A),
        encode_simple(OPC_SWAP_A_TRANS),
        encode_exec(OP_GEMM, ACT_RELU, wbank=1, acc_clear=1, round_en=1, shift_amt=1, bias_en=1),
        encode_simple(OPC_MOV_Y_TO_A),
        encode_exec(OP_MAXPOOL),
        encode_simple(OPC_HALT),
    ]
    await drv.load_program(prog)
    await drv.run_sequencer(wait_cycles=80)

    # Golden 2-layer NN computation
    Y1, _, _ = golden_compute(A_nn, W0, OP_GEMM, bias=bias_nn, bias_en=1, shift_amt=2, round_en=1, act_mode=ACT_LEAKYRELU)
    A2 = [[Y1[0][0], Y1[1][0]], [Y1[0][1], Y1[1][1]]]  # transposed
    Y2, _, _ = golden_compute(A2, W1, OP_GEMM, bias=bias_nn, bias_en=1, shift_amt=1, round_en=1, act_mode=ACT_RELU)
    exp_mx, exp_amx, exp_mn, exp_avg, exp_l1 = golden_pool(Y2)

    seq_st = await drv.read_reg(ADDR_SEQ_STATUS)
    assert (seq_st & 0x03) == 0x02, f"Expected SEQ_DONE=1, SEQ_BUSY=0, got {hex(seq_st)}"
    assert to_s8(await drv.read_reg(ADDR_POOL_MAX)) == exp_mx
    assert to_s8(await drv.read_reg(ADDR_Y00)) == exp_mx
    assert (await drv.read_reg(ADDR_Y01)) == exp_amx
    assert (await drv.read_reg(ADDR_ARGMAX_STAT) & 0x0F) == 6  # 6 executed ops before HALT
    perf_nn = (await drv.read_reg(ADDR_PERF_HI) << 8) | await drv.read_reg(ADDR_PERF_LO)
    assert perf_nn > 20, f"Expected full 2-layer NN perf counter > 20, got {perf_nn}"

    # Verify debug_mode=1 out_sel=2 shows live CRC8 on uo_out
    exp_crc_nn = golden_crc8([to_u8(exp_mx), exp_amx, to_u8(exp_mn), exp_l1])
    assert await drv.read_reg(ADDR_CRC8) == exp_crc_nn
    drv.debug_mode = 1
    drv.out_sel = 2
    drv._drive_ui()
    await ClockCycles(dut.clk, 2)
    assert int(dut.uo_out.value) == exp_crc_nn
    drv.debug_mode = 0

    # 7. Randomized Stress Regression (15 cases across GEMM/Hadamard, 4 activations, shift/round, banks, CRC-8)
    rng = random.Random(20261209)
    for idx in range(15):
        A_r = [[rng.randint(-128, 127), rng.randint(-128, 127)],
               [rng.randint(-128, 127), rng.randint(-128, 127)]]
        B_r = [[rng.randint(-128, 127), rng.randint(-128, 127)],
               [rng.randint(-128, 127), rng.randint(-128, 127)]]
        bias_r = (rng.randint(-128, 127), rng.randint(-128, 127))
        op_r = rng.choice([OP_GEMM, OP_HADAMARD])
        act_r = rng.randint(0, 3)
        wb_r = rng.randint(0, 1)
        be_r = rng.randint(0, 1)
        sh_r = rng.randint(0, 7)
        rd_r = rng.randint(0, 1)

        await drv.load_A(A_r)
        if wb_r == 0:
            await drv.load_B0(B_r)
        else:
            await drv.load_B1(B_r)
        await drv.load_bias(bias_r)
        await drv.run_single(op_mode=op_r, act_mode=act_r, wbank=wb_r, bias_en=be_r, acc_clear=1, round_en=rd_r, shift_amt=sh_r)
        Y_r = await drv.read_Y()
        exp_r, _, exp_sat_r = golden_compute(A_r, B_r, op_r, bias=bias_r, bias_en=be_r, shift_amt=sh_r, round_en=rd_r, act_mode=act_r)
        assert Y_r == exp_r, f"Random case {idx} mismatch: {Y_r} vs {exp_r}"
        assert ((int(dut.uio_out.value) >> 3) & 1) == exp_sat_r
        exp_crc_r = golden_crc8([to_u8(exp_r[0][0]), to_u8(exp_r[0][1]), to_u8(exp_r[1][0]), to_u8(exp_r[1][1])])
        assert await drv.read_reg(ADDR_CRC8) == exp_crc_r

    dut._log.info("ALL TinyNPU-Pro v2.0 TESTS PASSED (Multi-Op + 4-Act + 2-Layer Autonomous NN + CRC8 + 15 Random)!")

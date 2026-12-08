# SPDX-FileCopyrightText: © 2026 Soochow University IC Engineering Course Project
# SPDX-License-Identifier: Apache-2.0

import random
import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

# Register addresses
ADDR_CTRL   = 0x0
ADDR_STATUS = 0x1
ADDR_A00    = 0x2
ADDR_A01    = 0x3
ADDR_A10    = 0x4
ADDR_A11    = 0x5
ADDR_B00    = 0x6
ADDR_B01    = 0x7
ADDR_B10    = 0x8
ADDR_B11    = 0x9
ADDR_BIAS0  = 0xA
ADDR_BIAS1  = 0xB
ADDR_Y00    = 0xC
ADDR_Y01    = 0xD
ADDR_Y10    = 0xE
ADDR_Y11    = 0xF


def to_u8(val: int) -> int:
    return val & 0xFF


def to_s8(val: int) -> int:
    val &= 0xFF
    return val - 256 if val >= 128 else val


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


class NpuDriver:
    def __init__(self, dut):
        self.dut = dut
        self.relu_pin = 0
        self.out_sel = 0
        self.debug_mode = 0
        self.start_ext = 0

    def _drive_ui(self, sclk=0, mosi=0, cs_n=1):
        self.dut.ui_in.value = pack_ui(
            sclk=sclk,
            mosi=mosi,
            cs_n=cs_n,
            start_ext=self.start_ext,
            relu_pin=self.relu_pin,
            out_sel=self.out_sel,
            debug_mode=self.debug_mode,
        )

    async def reset(self):
        self.dut.ena.value = 1
        self.dut.uio_in.value = 0
        self.relu_pin = 0
        self.out_sel = 0
        self.debug_mode = 0
        self.start_ext = 0
        self._drive_ui(sclk=0, mosi=0, cs_n=1)
        self.dut.rst_n.value = 0
        await ClockCycles(self.dut.clk, 10)
        self.dut.rst_n.value = 1
        await ClockCycles(self.dut.clk, 4)

    async def spi_transfer(self, frame16: int) -> int:
        rx = 0
        self._drive_ui(sclk=0, mosi=0, cs_n=0)
        await ClockCycles(self.dut.clk, 4)

        for i in range(15, -1, -1):
            bit_out = (frame16 >> i) & 1
            self._drive_ui(sclk=0, mosi=bit_out, cs_n=0)
            await ClockCycles(self.dut.clk, 4)

            # Rising edge of SCLK: sample MISO (uio_out[0])
            self._drive_ui(sclk=1, mosi=bit_out, cs_n=0)
            await ClockCycles(self.dut.clk, 4)
            miso = (int(self.dut.uio_out.value) >> 0) & 1
            rx = (rx << 1) | miso

        # Final falling edge and deassert CS_N
        self._drive_ui(sclk=0, mosi=0, cs_n=0)
        await ClockCycles(self.dut.clk, 4)
        self._drive_ui(sclk=0, mosi=0, cs_n=1)
        await ClockCycles(self.dut.clk, 4)
        return rx & 0xFF

    async def write_reg(self, addr: int, data: int):
        frame = (1 << 15) | ((addr & 0xF) << 8) | (data & 0xFF)
        await self.spi_transfer(frame)

    async def read_reg(self, addr: int) -> int:
        frame = (0 << 15) | ((addr & 0xF) << 8)
        return await self.spi_transfer(frame)

    async def load_matrices(self, A, B, bias=(0, 0)):
        await self.write_reg(ADDR_A00, to_u8(A[0][0]))
        await self.write_reg(ADDR_A01, to_u8(A[0][1]))
        await self.write_reg(ADDR_A10, to_u8(A[1][0]))
        await self.write_reg(ADDR_A11, to_u8(A[1][1]))
        await self.write_reg(ADDR_B00, to_u8(B[0][0]))
        await self.write_reg(ADDR_B01, to_u8(B[0][1]))
        await self.write_reg(ADDR_B10, to_u8(B[1][0]))
        await self.write_reg(ADDR_B11, to_u8(B[1][1]))
        await self.write_reg(ADDR_BIAS0, to_u8(bias[0]))
        await self.write_reg(ADDR_BIAS1, to_u8(bias[1]))

    async def start_and_wait(self, acc_clear=1, round_en=0, shift_amt=0, relu_en=0):
        ctrl = (
            ((acc_clear & 1) << 6)
            | ((round_en & 1) << 5)
            | ((shift_amt & 7) << 2)
            | ((relu_en & 1) << 1)
            | 1
        )
        await self.write_reg(ADDR_CTRL, ctrl)
        await ClockCycles(self.dut.clk, 20)

    async def read_outputs(self):
        y00 = to_s8(await self.read_reg(ADDR_Y00))
        y01 = to_s8(await self.read_reg(ADDR_Y01))
        y10 = to_s8(await self.read_reg(ADDR_Y10))
        y11 = to_s8(await self.read_reg(ADDR_Y11))
        return [[y00, y01], [y10, y11]]


def golden_postproc(acc: int, bias: int, shift_amt: int, round_en: int, relu_en: int):
    val = acc + bias
    if round_en and shift_amt > 0:
        val += 1 << (shift_amt - 1)
    val = val >> shift_amt  # Python >> on signed int is arithmetic right shift
    if relu_en and val < 0:
        val = 0
    sat = 0
    if val > 127:
        val = 127
        sat = 1
    elif val < -128:
        val = -128
        sat = 1
    return val, sat


def golden_gemm(A, B, bias=(0, 0), shift_amt=0, round_en=0, relu_en=0, prev_acc=None):
    if prev_acc is None:
        acc = [[0, 0], [0, 0]]
    else:
        acc = [row[:] for row in prev_acc]
    for r in range(2):
        for c in range(2):
            acc[r][c] += A[r][0] * B[0][c] + A[r][1] * B[1][c]
    Y = [[0, 0], [0, 0]]
    any_sat = 0
    for r in range(2):
        for c in range(2):
            y_val, sat = golden_postproc(acc[r][c], bias[c], shift_amt, round_en, relu_en)
            Y[r][c] = y_val
            any_sat |= sat
    return Y, acc, any_sat


@cocotb.test()
async def test_tinynpu_full_suite(dut):
    """Comprehensive functional verification of TinyNPU-2x2 (RTL & Gate-Level compatible)."""
    clock = Clock(dut.clk, 20, unit="ns")  # 50 MHz
    cocotb.start_soon(clock.start())

    drv = NpuDriver(dut)
    await drv.reset()

    # Check IO direction configuration
    assert int(dut.uio_oe.value) == 0x1F, f"Expected uio_oe=0x1F, got {hex(int(dut.uio_oe.value))}"

    # 1. Reset status & SPI read/write sanity
    status = await drv.read_reg(ADDR_STATUS)
    ctrl = await drv.read_reg(ADDR_CTRL)
    assert status == 0x10, f"Expected reset STATUS=0x10, got {hex(status)}"
    assert ctrl == 0x40, f"Expected reset CTRL=0x40, got {hex(ctrl)}"

    # 2. Positive 2x2 matrix multiply + parallel output mux verification
    A = [[1, 2], [3, 4]]
    B = [[5, 6], [7, 8]]
    await drv.load_matrices(A, B)
    await drv.start_and_wait(acc_clear=1, round_en=0, shift_amt=0, relu_en=0)

    Y = await drv.read_outputs()
    exp_Y, _, exp_sat = golden_gemm(A, B)
    assert Y == exp_Y, f"Test2 mismatch: got {Y}, expected {exp_Y}"
    status = await drv.read_reg(ADDR_STATUS)
    assert (status & 0x0F) == 0x0A, f"Expected ACC_VALID=1, SAT=0, DONE=1, BUSY=0; got {hex(status)}"

    # Verify parallel uo_out mux for all 4 elements
    flat_exp = [19, 22, 43, 50]
    for idx in range(4):
        drv.out_sel = idx
        drv.debug_mode = 0
        drv._drive_ui()
        await ClockCycles(dut.clk, 2)
        assert to_s8(int(dut.uo_out.value)) == flat_exp[idx], f"Parallel mux sel={idx} failed"

    # 3. Signed negative + per-channel bias + ReLU off / on
    A = [[-3, 4], [2, -5]]
    B = [[6, -2], [-1, 3]]
    bias = (5, -10)
    await drv.load_matrices(A, B, bias)
    await drv.start_and_wait(acc_clear=1, relu_en=0)
    Y_lin = await drv.read_outputs()
    exp_lin, _, _ = golden_gemm(A, B, bias=bias, relu_en=0)
    assert Y_lin == exp_lin, f"Test3 linear mismatch: got {Y_lin}, expected {exp_lin}"

    await drv.start_and_wait(acc_clear=1, relu_en=1)
    Y_relu = await drv.read_outputs()
    exp_relu, _, _ = golden_gemm(A, B, bias=bias, relu_en=1)
    assert Y_relu == exp_relu, f"Test3 ReLU mismatch: got {Y_relu}, expected {exp_relu}"

    # 4. Quantization right-shift + round-half-up
    A = [[10, 20], [-15, 30]]
    B = [[12, -8], [6, 14]]
    bias = (4, -4)
    await drv.load_matrices(A, B, bias)
    await drv.start_and_wait(acc_clear=1, round_en=1, shift_amt=3, relu_en=0)
    Y_q = await drv.read_outputs()
    exp_q, _, exp_sat = golden_gemm(A, B, bias=bias, shift_amt=3, round_en=1, relu_en=0)
    assert Y_q == exp_q, f"Test4 quantization mismatch: got {Y_q}, expected {exp_q}"
    assert (((int(dut.uio_out.value) >> 3) & 1) == exp_sat)

    # 5. INT8 saturation clamping & debug_mode accumulator LSB
    A = [[127, 127], [-128, -128]]
    B = [[10, -10], [10, -10]]
    await drv.load_matrices(A, B, (0, 0))
    await drv.start_and_wait(acc_clear=1, round_en=0, shift_amt=0, relu_en=0)
    Y_sat = await drv.read_outputs()
    exp_sat_Y, exp_acc, exp_sat = golden_gemm(A, B)
    assert Y_sat == exp_sat_Y, f"Test5 saturation mismatch: got {Y_sat}, expected {exp_sat_Y}"
    assert ((int(dut.uio_out.value) >> 3) & 1) == 1, "Expected sat_flag=1"

    drv.out_sel = 0
    drv.debug_mode = 1
    drv._drive_ui()
    await ClockCycles(dut.clk, 2)
    assert int(dut.uo_out.value) == (exp_acc[0][0] & 0xFF), "Debug mode ACC00 LSB mismatch"
    drv.debug_mode = 0

    # 6. Multi-tile GEMM accumulation (ACC_CLEAR=0)
    A1 = [[1, 2], [3, 4]]
    B1 = [[2, 0], [1, 3]]
    await drv.load_matrices(A1, B1, (0, 0))
    await drv.start_and_wait(acc_clear=1, round_en=0, shift_amt=0, relu_en=0)
    _, acc1, _ = golden_gemm(A1, B1)

    A2 = [[5, -1], [2, 1]]
    B2 = [[3, 2], [4, -2]]
    await drv.load_matrices(A2, B2, (0, 0))
    await drv.start_and_wait(acc_clear=0, round_en=0, shift_amt=0, relu_en=0)
    Y_tiled = await drv.read_outputs()
    exp_tiled, _, _ = golden_gemm(A2, B2, prev_acc=acc1)
    assert Y_tiled == exp_tiled, f"Test6 tiled GEMM mismatch: got {Y_tiled}, expected {exp_tiled}"

    # 7. External hardware trigger (start_ext) + soft reset
    A_ext = [[2, 1], [0, 3]]
    B_ext = [[4, 5], [6, 7]]
    await drv.load_matrices(A_ext, B_ext, (0, 0))
    await drv.write_reg(ADDR_CTRL, 0x40)  # ACC_CLEAR=1, no START
    drv.start_ext = 1
    drv._drive_ui()
    await ClockCycles(dut.clk, 4)
    drv.start_ext = 0
    drv._drive_ui()
    await ClockCycles(dut.clk, 20)
    Y_ext = await drv.read_outputs()
    exp_ext, _, _ = golden_gemm(A_ext, B_ext)
    assert Y_ext == exp_ext, f"Test7 external trigger mismatch: got {Y_ext}, expected {exp_ext}"

    # Soft reset check
    await drv.write_reg(ADDR_CTRL, 0x80)
    await ClockCycles(dut.clk, 4)
    assert await drv.read_reg(ADDR_Y00) == 0
    assert await drv.read_reg(ADDR_STATUS) == 0x10

    # 8. Randomized regression (15 cases covering signed/shift/round/ReLU/sat)
    rng = random.Random(20261208)
    for case_idx in range(15):
        A_r = [[rng.randint(-128, 127), rng.randint(-128, 127)],
               [rng.randint(-128, 127), rng.randint(-128, 127)]]
        B_r = [[rng.randint(-128, 127), rng.randint(-128, 127)],
               [rng.randint(-128, 127), rng.randint(-128, 127)]]
        bias_r = (rng.randint(-128, 127), rng.randint(-128, 127))
        shift_r = rng.randint(0, 7)
        round_r = rng.randint(0, 1)
        relu_r = rng.randint(0, 1)

        await drv.load_matrices(A_r, B_r, bias_r)
        await drv.start_and_wait(acc_clear=1, round_en=round_r, shift_amt=shift_r, relu_en=relu_r)
        Y_r = await drv.read_outputs()
        exp_r, _, exp_sat_r = golden_gemm(A_r, B_r, bias=bias_r, shift_amt=shift_r, round_en=round_r, relu_en=relu_r)
        assert Y_r == exp_r, f"Random case {case_idx} mismatch: got {Y_r}, exp {exp_r}"
        got_sat_r = (int(dut.uio_out.value) >> 3) & 1
        assert got_sat_r == exp_sat_r, f"Random case {case_idx} sat mismatch: got {got_sat_r}, exp {exp_sat_r}"

    dut._log.info("ALL TinyNPU-2x2 TESTS PASSED (7 directed + 15 randomized cases)!")

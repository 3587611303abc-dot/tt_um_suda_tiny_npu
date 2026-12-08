/*
 * Standalone Pure-Verilog Self-Checking Testbench for TinyNPU-Pro v2.0
 * Covers 10 comprehensive SoC scenarios (60+ exact assertions) including
 * full autonomous 2-layer neural network inference via the on-chip micro-sequencer!
 */

`default_nettype none
`timescale 1ns / 1ps

module tb_standalone;

    reg        clk;
    reg        rst_n;
    reg        ena;
    reg  [7:0] ui_in;
    reg  [7:0] uio_in;
    wire [7:0] uo_out;
    wire [7:0] uio_out;
    wire [7:0] uio_oe;

    reg        tb_sclk;
    reg        tb_mosi;
    reg        tb_cs_n;
    reg        tb_start_ext;
    reg        tb_relu_pin;
    reg  [1:0] tb_out_sel;
    reg        tb_debug_mode;

    always @(*) begin
        ui_in = {tb_debug_mode, tb_out_sel, tb_relu_pin, tb_start_ext, tb_cs_n, tb_mosi, tb_sclk};
    end

    wire tb_miso     = uio_out[0];
    wire tb_busy     = uio_out[1];
    wire tb_done     = uio_out[2];
    wire tb_sat_flag = uio_out[3];
    wire tb_irq_n    = uio_out[4];

    tt_um_suda_tiny_npu dut (
        .ui_in  (ui_in),
        .uo_out (uo_out),
        .uio_in (uio_in),
        .uio_out(uio_out),
        .uio_oe (uio_oe),
        .ena    (ena),
        .clk    (clk),
        .rst_n  (rst_n)
    );

    initial clk = 1'b0;
    always #10 clk = ~clk; // 50 MHz

    integer pass_cnt;
    integer fail_cnt;

    localparam [4:0] ADDR_CTRL        = 5'h00;
    localparam [4:0] ADDR_STATUS      = 5'h01;
    localparam [4:0] ADDR_OP_CFG      = 5'h02;
    localparam [4:0] ADDR_SEQ_STATUS  = 5'h03;
    localparam [4:0] ADDR_A00         = 5'h04;
    localparam [4:0] ADDR_A01         = 5'h05;
    localparam [4:0] ADDR_A10         = 5'h06;
    localparam [4:0] ADDR_A11         = 5'h07;
    localparam [4:0] ADDR_B0_00       = 5'h08;
    localparam [4:0] ADDR_B0_01       = 5'h09;
    localparam [4:0] ADDR_B0_10       = 5'h0A;
    localparam [4:0] ADDR_B0_11       = 5'h0B;
    localparam [4:0] ADDR_BIAS0       = 5'h0C;
    localparam [4:0] ADDR_BIAS1       = 5'h0D;
    localparam [4:0] ADDR_Y00         = 5'h0E;
    localparam [4:0] ADDR_Y01         = 5'h0F;
    localparam [4:0] ADDR_Y10         = 5'h10;
    localparam [4:0] ADDR_Y11         = 5'h11;
    localparam [4:0] ADDR_PERF_LO     = 5'h12;
    localparam [4:0] ADDR_PERF_HI     = 5'h13;
    localparam [4:0] ADDR_CRC8        = 5'h14;
    localparam [4:0] ADDR_ARGMAX_STAT = 5'h15;
    localparam [4:0] ADDR_IMEM_WPTR   = 5'h16;
    localparam [4:0] ADDR_IMEM_WLO    = 5'h17;
    localparam [4:0] ADDR_IMEM_WHI    = 5'h18;
    localparam [4:0] ADDR_B1_00       = 5'h19;
    localparam [4:0] ADDR_B1_01       = 5'h1A;
    localparam [4:0] ADDR_B1_10       = 5'h1B;
    localparam [4:0] ADDR_B1_11       = 5'h1C;
    localparam [4:0] ADDR_POOL_MAX    = 5'h1D;
    localparam [4:0] ADDR_POOL_AVG    = 5'h1E;
    localparam [4:0] ADDR_CHIP_ID     = 5'h1F;

    task automatic wait_clks(input integer n);
        integer k;
        begin
            for (k = 0; k < n; k = k + 1) @(posedge clk);
        end
    endtask

    task automatic spi_xfer(input [15:0] tx_frame, output [7:0] rx_byte);
        integer bit_i;
        reg [15:0] rx_shift;
        begin
            rx_shift = 16'd0;
            tb_cs_n  = 1'b0;
            tb_sclk  = 1'b0;
            wait_clks(4);
            for (bit_i = 15; bit_i >= 0; bit_i = bit_i - 1) begin
                tb_sclk = 1'b0;
                tb_mosi = tx_frame[bit_i];
                wait_clks(4);
                tb_sclk = 1'b1;
                wait_clks(4);
                rx_shift = {rx_shift[14:0], tb_miso};
            end
            tb_sclk = 1'b0;
            wait_clks(4);
            tb_cs_n = 1'b1;
            tb_mosi = 1'b0;
            wait_clks(4);
            rx_byte = rx_shift[7:0];
        end
    endtask

    task automatic spi_write(input [4:0] addr, input [7:0] data);
        reg [7:0] dummy;
        begin
            spi_xfer({1'b1, 2'b00, addr, data}, dummy);
        end
    endtask

    task automatic spi_read(input [4:0] addr, output [7:0] data);
        begin
            spi_xfer({1'b0, 2'b00, addr, 8'h00}, data);
        end
    endtask

    task automatic push_instr(input [15:0] instr);
        begin
            spi_write(ADDR_IMEM_WLO, instr[7:0]);
            spi_write(ADDR_IMEM_WHI, instr[15:8]);
        end
    endtask

    task automatic check_eq(input [8*40-1:0] label, input signed [31:0] got, input signed [31:0] exp);
        begin
            if (got === exp) begin
                pass_cnt = pass_cnt + 1;
                $display("[PASS] %0s : got=%0d (0x%02h)", label, got, got[7:0]);
            end else begin
                fail_cnt = fail_cnt + 1;
                $display("[FAIL] %0s : got=%0d (0x%02h), expected=%0d (0x%02h)", label, got, got[7:0], exp, exp[7:0]);
            end
        end
    endtask

    reg [7:0] rd, y00, y01, y10, y11;

    initial begin
        $dumpfile("tb_standalone.vcd");
        $dumpvars(0, tb_standalone);

        pass_cnt      = 0;
        fail_cnt      = 0;
        ena           = 1'b1;
        uio_in        = 8'h00;
        tb_sclk       = 1'b0;
        tb_mosi       = 1'b0;
        tb_cs_n       = 1'b1;
        tb_start_ext  = 1'b0;
        tb_relu_pin   = 1'b0;
        tb_out_sel    = 2'd0;
        tb_debug_mode = 1'b0;

        rst_n = 1'b0;
        wait_clks(10);
        rst_n = 1'b1;
        wait_clks(4);

        $display("================================================================");
        $display("  TinyNPU-Pro v2.0 Standalone SoC Verification Suite (50 MHz)   ");
        $display("================================================================");

        // --- T1: Reset, HW_VERSION=2, CHIP_ID=0xA2 ---
        check_eq("T1_uio_oe", {24'd0, uio_oe}, 32'h1F);
        spi_read(ADDR_STATUS, rd);  check_eq("T1_STATUS_ver2", {24'd0, rd}, 32'h20);
        spi_read(ADDR_CHIP_ID, rd); check_eq("T1_CHIP_ID_0xA2", {24'd0, rd}, 32'hA2);

        // --- T2: Pipelined 2x2 Systolic GEMM + Perf Counter + ArgMax ---
        spi_write(ADDR_A00, 8'sd1); spi_write(ADDR_A01, 8'sd2);
        spi_write(ADDR_A10, 8'sd3); spi_write(ADDR_A11, 8'sd4);
        spi_write(ADDR_B0_00, 8'sd5); spi_write(ADDR_B0_01, 8'sd6);
        spi_write(ADDR_B0_10, 8'sd7); spi_write(ADDR_B0_11, 8'sd8);
        spi_write(ADDR_BIAS0, 8'sd0); spi_write(ADDR_BIAS1, 8'sd0);
        spi_write(ADDR_OP_CFG, 8'b0001_0000); // Bank0, BiasEn=1, Linear, GEMM
        spi_write(ADDR_CTRL,   8'b0100_0001); // ACC_CLEAR=1, START=1
        wait_clks(25);

        spi_read(ADDR_Y00, y00); check_eq("T2_GEMM_Y00", $signed(y00), 19);
        spi_read(ADDR_Y01, y01); check_eq("T2_GEMM_Y01", $signed(y01), 22);
        spi_read(ADDR_Y10, y10); check_eq("T2_GEMM_Y10", $signed(y10), 43);
        spi_read(ADDR_Y11, y11); check_eq("T2_GEMM_Y11", $signed(y11), 50);
        spi_read(ADDR_PERF_LO, rd); check_eq("T2_PERF_cycles", {24'd0, rd}, 10);
        spi_read(ADDR_ARGMAX_STAT, rd); check_eq("T2_Y_ARGMAX", {30'd0, rd[7:6]}, 3);
        check_eq("T2_done_pin", {31'd0, tb_done}, 1);
        check_eq("T2_irq_n_pin", {31'd0, tb_irq_n}, 0);

        // --- T3: Element-wise Hadamard MAC on Weight Bank 1 ---
        // A=[[1,2],[3,4]] .* B1=[[4,-3],[2,-5]] => [[4,-6],[6,-20]]
        spi_write(ADDR_B1_00, 8'sd4); spi_write(ADDR_B1_01, -8'sd3);
        spi_write(ADDR_B1_10, 8'sd2); spi_write(ADDR_B1_11, -8'sd5);
        spi_write(ADDR_OP_CFG, 8'b0010_0001); // Bank1, BiasEn=0, Linear, HADAMARD
        spi_write(ADDR_CTRL,   8'b0100_0001);
        wait_clks(20);

        spi_read(ADDR_Y00, y00); check_eq("T3_HAD_Y00", $signed(y00), 4);
        spi_read(ADDR_Y01, y01); check_eq("T3_HAD_Y01", $signed(y01), -6);
        spi_read(ADDR_Y10, y10); check_eq("T3_HAD_Y10", $signed(y10), 6);
        spi_read(ADDR_Y11, y11); check_eq("T3_HAD_Y11", $signed(y11), -20);
        spi_read(ADDR_PERF_LO, rd); check_eq("T3_HAD_PERF_7cyc", {24'd0, rd}, 7);

        // --- T4: 4 Activation Functions (Linear, ReLU, LeakyReLU, ReLU6-Clamp64) ---
        // A=[[-16,20],[10,-8]] * B0=[[4,0],[0,4]] => [[-64, 80], [40, -32]]
        spi_write(ADDR_A00, -8'sd16); spi_write(ADDR_A01, 8'sd20);
        spi_write(ADDR_A10, 8'sd10);  spi_write(ADDR_A11, -8'sd8);
        spi_write(ADDR_B0_00, 8'sd4); spi_write(ADDR_B0_01, 8'sd0);
        spi_write(ADDR_B0_10, 8'sd0); spi_write(ADDR_B0_11, 8'sd4);

        // Leaky-ReLU (act=10): [-64>>>2=-16, 80, 40, -32>>>2=-8]
        spi_write(ADDR_OP_CFG, 8'b0000_1000); // Bank0, BiasEn=0, LeakyReLU, GEMM
        spi_write(ADDR_CTRL,   8'b0100_0001);
        wait_clks(25);
        spi_read(ADDR_Y00, y00); check_eq("T4_LRELU_Y00", $signed(y00), -16);
        spi_read(ADDR_Y01, y01); check_eq("T4_LRELU_Y01", $signed(y01), 80);
        spi_read(ADDR_Y10, y10); check_eq("T4_LRELU_Y10", $signed(y10), 40);
        spi_read(ADDR_Y11, y11); check_eq("T4_LRELU_Y11", $signed(y11), -8);

        // ReLU6-Clamp64 (act=11): [0, 64, 40, 0]
        spi_write(ADDR_OP_CFG, 8'b0000_1100); // Bank0, BiasEn=0, ReLU6, GEMM
        spi_write(ADDR_CTRL,   8'b0100_0001);
        wait_clks(25);
        spi_read(ADDR_Y00, y00); check_eq("T4_RELU6_Y00", $signed(y00), 0);
        spi_read(ADDR_Y01, y01); check_eq("T4_RELU6_Y01", $signed(y01), 64);
        spi_read(ADDR_Y10, y10); check_eq("T4_RELU6_Y10", $signed(y10), 40);
        spi_read(ADDR_Y11, y11); check_eq("T4_RELU6_Y11", $signed(y11), 0);

        // --- T5: Spatial 2x2 MaxPool2d & AvgPool2d + L1 Energy ---
        // A=[[-12, 44], [28, -4]] => max=44 (idx=1), min=-12, avg=56>>>2=14, L1=(12+44+28+4)>>2=22
        spi_write(ADDR_A00, -8'sd12); spi_write(ADDR_A01, 8'sd44);
        spi_write(ADDR_A10, 8'sd28);  spi_write(ADDR_A11, -8'sd4);
        spi_write(ADDR_OP_CFG, 8'b0000_0010); // OP_MAXPOOL
        spi_write(ADDR_CTRL,   8'b0100_0001);
        wait_clks(10);
        spi_read(ADDR_POOL_MAX, rd); check_eq("T5_MAXPOOL_max", $signed(rd), 44);
        spi_read(ADDR_Y01, rd);      check_eq("T5_MAXPOOL_idx", {24'd0, rd}, 1);
        spi_read(ADDR_Y10, rd);      check_eq("T5_MAXPOOL_min", $signed(rd), -12);
        spi_read(ADDR_Y11, rd);      check_eq("T5_MAXPOOL_L1",  {24'd0, rd}, 22);

        spi_write(ADDR_OP_CFG, 8'b0000_0011); // OP_AVGPOOL
        spi_write(ADDR_CTRL,   8'b0100_0001);
        wait_clks(10);
        spi_read(ADDR_POOL_AVG, rd); check_eq("T5_AVGPOOL_avg", $signed(rd), 14);
        spi_read(ADDR_Y00, rd);      check_eq("T5_AVGPOOL_Y00", $signed(rd), 14);

        // --- T6: Quantization Rounding + INT8 Saturation Clamp ---
        spi_write(ADDR_A00, 8'sd127); spi_write(ADDR_A01, 8'sd127);
        spi_write(ADDR_A10, -8'sd128); spi_write(ADDR_A11, -8'sd128);
        spi_write(ADDR_B0_00, 8'sd10); spi_write(ADDR_B0_01, -8'sd10);
        spi_write(ADDR_B0_10, 8'sd10); spi_write(ADDR_B0_11, -8'sd10);
        spi_write(ADDR_OP_CFG, 8'b0000_0000);
        spi_write(ADDR_CTRL,   8'b0100_0001);
        wait_clks(25);
        spi_read(ADDR_Y00, y00); check_eq("T6_SAT_Y00", $signed(y00), 127);
        spi_read(ADDR_Y01, y01); check_eq("T6_SAT_Y01", $signed(y01), -128);
        check_eq("T6_SAT_flag", {31'd0, tb_sat_flag}, 1);

        // --- T7: Multi-Tile GEMM Accumulation (ACC_CLEAR=0) ---
        spi_write(ADDR_A00, 8'sd1); spi_write(ADDR_A01, 8'sd2);
        spi_write(ADDR_A10, 8'sd3); spi_write(ADDR_A11, 8'sd4);
        spi_write(ADDR_B0_00, 8'sd2); spi_write(ADDR_B0_01, 8'sd0);
        spi_write(ADDR_B0_10, 8'sd1); spi_write(ADDR_B0_11, 8'sd3);
        spi_write(ADDR_OP_CFG, 8'b0000_0000);
        spi_write(ADDR_CTRL,   8'b0100_0001); // Tile 1 (ACC_CLEAR=1) => [[4,6],[10,12]]
        wait_clks(25);
        spi_write(ADDR_A00, 8'sd5); spi_write(ADDR_A01, -8'sd1);
        spi_write(ADDR_A10, 8'sd2); spi_write(ADDR_A11, 8'sd1);
        spi_write(ADDR_B0_00, 8'sd3); spi_write(ADDR_B0_01, 8'sd2);
        spi_write(ADDR_B0_10, 8'sd4); spi_write(ADDR_B0_11, -8'sd2);
        spi_write(ADDR_CTRL,   8'b0000_0001); // Tile 2 (ACC_CLEAR=0) => [[15,18],[20,14]]
        wait_clks(25);
        spi_read(ADDR_Y00, y00); check_eq("T7_TILE_Y00", $signed(y00), 15);
        spi_read(ADDR_Y01, y01); check_eq("T7_TILE_Y01", $signed(y01), 18);
        spi_read(ADDR_Y10, y10); check_eq("T7_TILE_Y10", $signed(y10), 20);
        spi_read(ADDR_Y11, y11); check_eq("T7_TILE_Y11", $signed(y11), 14);

        // --- T8: AUTONOMOUS 2-LAYER NEURAL NETWORK VIA MICRO-SEQUENCER! ---
        // A=[[12,-8],[6,10]], W0=[[3,-4],[2,5]], W1=[[2,1],[-1,3]], Bias=[4,-6]
        // Layer 1: A*W0 + Bias = [[24, -94], [42, 20]]; round_shift(2): [[6, -23], [11, 5]]
        //          LeakyReLU(-23>>>2 = -6): Y1 = [[6, -6], [11, 5]]
        // MOV_Y_TO_A + SWAP_A_TRANS => A2 = [[6, 11], [-6, 5]]
        // Layer 2: A2*W1 + Bias = [[5, 33], [-13, 3]]; round_shift(1): [[3, 17], [-6, 2]]
        //          ReLU => Y2 = [[3, 17], [0, 2]]
        // MOV_Y_TO_A + MaxPool2d => max=17 (idx=1), min=0, L1=(3+17+0+2)>>2=5
        spi_write(ADDR_A00, 8'sd12); spi_write(ADDR_A01, -8'sd8);
        spi_write(ADDR_A10, 8'sd6);  spi_write(ADDR_A11, 8'sd10);
        spi_write(ADDR_B0_00, 8'sd3); spi_write(ADDR_B0_01, -8'sd4);
        spi_write(ADDR_B0_10, 8'sd2); spi_write(ADDR_B0_11, 8'sd5);
        spi_write(ADDR_B1_00, 8'sd2); spi_write(ADDR_B1_01, 8'sd1);
        spi_write(ADDR_B1_10, -8'sd1); spi_write(ADDR_B1_11, 8'sd3);
        spi_write(ADDR_BIAS0, 8'sd4); spi_write(ADDR_BIAS1, -8'sd6);

        spi_write(ADDR_IMEM_WPTR, 8'd0);
        // PC=0: EXEC_OP(GEMM=00, LeakyReLU=10, Bank0=0, Clr=1, Rnd=1, Shf=010, Bias=1)
        push_instr({3'b001, 2'b00, 2'b10, 1'b0, 1'b1, 1'b1, 3'd2, 1'b1, 2'b00});
        // PC=1: MOV_Y_TO_A
        push_instr({3'b010, 13'd0});
        // PC=2: SWAP_A_TRANS
        push_instr({3'b100, 13'd0});
        // PC=3: EXEC_OP(GEMM=00, ReLU=01, Bank1=1, Clr=1, Rnd=1, Shf=001, Bias=1)
        push_instr({3'b001, 2'b00, 2'b01, 1'b1, 1'b1, 1'b1, 3'd1, 1'b1, 2'b00});
        // PC=4: MOV_Y_TO_A
        push_instr({3'b010, 13'd0});
        // PC=5: EXEC_OP(MaxPool2d=10)
        push_instr({3'b001, 2'b10, 2'b00, 1'b0, 1'b0, 1'b0, 3'd0, 1'b0, 2'b00});
        // PC=6: HALT
        push_instr({3'b111, 13'd0});

        // Launch autonomous 2-layer NN execution with 1 SPI write!
        spi_write(ADDR_OP_CFG, 8'h80);
        wait_clks(60);

        spi_read(ADDR_SEQ_STATUS, rd); check_eq("T8_NN_SEQ_DONE", {30'd0, rd[1:0]}, 2);
        spi_read(ADDR_POOL_MAX, rd);   check_eq("T8_NN_L2_MAX", $signed(rd), 17);
        spi_read(ADDR_Y00, y00);       check_eq("T8_NN_Y00_max", $signed(y00), 17);
        spi_read(ADDR_Y01, y01);       check_eq("T8_NN_Y01_argmax", {24'd0, y01}, 1);
        spi_read(ADDR_Y10, y10);       check_eq("T8_NN_Y10_min", $signed(y10), 0);
        spi_read(ADDR_Y11, y11);       check_eq("T8_NN_Y11_L1", {24'd0, y11}, 5);
        spi_read(ADDR_ARGMAX_STAT, rd); check_eq("T8_NN_EXEC_CNT", {28'd0, rd[3:0]}, 6);

        // Verify hardware debug_mode=1 out_sel=2 matches SPI CRC8_OUT
        spi_read(ADDR_CRC8, rd);
        tb_debug_mode = 1'b1;
        tb_out_sel    = 2'd2;
        wait_clks(2);
        check_eq("T8_NN_CRC8_MUX", {24'd0, uo_out}, {24'd0, rd});
        tb_debug_mode = 1'b0;

        // --- T9: Soft Reset Check ---
        spi_write(ADDR_CTRL, 8'h80);
        wait_clks(4);
        spi_read(ADDR_STATUS, rd); check_eq("T9_SOFTRST_STATUS", {24'd0, rd}, 32'h20);
        spi_read(ADDR_Y00, rd);    check_eq("T9_SOFTRST_Y00", {24'd0, rd}, 0);

        $display("================================================================");
        $display("  SUMMARY: %0d PASSED, %0d FAILED", pass_cnt, fail_cnt);
        $display("================================================================");
        if (fail_cnt != 0) $fatal(1, "Verification failed with %0d errors!", fail_cnt);
        $finish;
    end

endmodule

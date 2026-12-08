/*
 * Standalone Pure-Verilog Self-Checking Testbench for TinyNPU-2x2
 * Runs directly with Icarus Verilog (`iverilog` + `vvp`) without external dependencies.
 * Generates waveform dump `tb_standalone.vcd`.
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

    // Convenience aliases for ui_in fields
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

    // 50 MHz system clock (20 ns period)
    initial clk = 1'b0;
    always #10 clk = ~clk;

    integer pass_cnt;
    integer fail_cnt;

    // Register address constants
    localparam [3:0] ADDR_CTRL   = 4'h0;
    localparam [3:0] ADDR_STATUS = 4'h1;
    localparam [3:0] ADDR_A00    = 4'h2;
    localparam [3:0] ADDR_A01    = 4'h3;
    localparam [3:0] ADDR_A10    = 4'h4;
    localparam [3:0] ADDR_A11    = 4'h5;
    localparam [3:0] ADDR_B00    = 4'h6;
    localparam [3:0] ADDR_B01    = 4'h7;
    localparam [3:0] ADDR_B10    = 4'h8;
    localparam [3:0] ADDR_B11    = 4'h9;
    localparam [3:0] ADDR_BIAS0  = 4'hA;
    localparam [3:0] ADDR_BIAS1  = 4'hB;
    localparam [3:0] ADDR_Y00    = 4'hC;
    localparam [3:0] ADDR_Y01    = 4'hD;
    localparam [3:0] ADDR_Y10    = 4'hE;
    localparam [3:0] ADDR_Y11    = 4'hF;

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

    task automatic spi_write(input [3:0] addr, input [7:0] data);
        reg [7:0] dummy;
        begin
            spi_xfer({1'b1, 3'b000, addr, data}, dummy);
        end
    endtask

    task automatic spi_read(input [3:0] addr, output [7:0] data);
        begin
            spi_xfer({1'b0, 3'b000, addr, 8'h00}, data);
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

    reg [7:0] rd_val;
    reg [7:0] y00, y01, y10, y11;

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

        // Hardware reset
        rst_n = 1'b0;
        wait_clks(10);
        rst_n = 1'b1;
        wait_clks(4);

        $display("============================================================");
        $display("  TinyNPU-2x2 Standalone RTL Verification Suite (50 MHz)    ");
        $display("============================================================");

        // --- TEST 1: Reset defaults & IO directions ---
        check_eq("T1_uio_oe", {24'd0, uio_oe}, 32'h1F);
        spi_read(ADDR_STATUS, rd_val);
        check_eq("T1_STATUS_reset", {24'd0, rd_val}, 32'h10);
        spi_read(ADDR_CTRL, rd_val);
        check_eq("T1_CTRL_reset", {24'd0, rd_val}, 32'h40);

        // --- TEST 2: Positive 2x2 Matrix Multiplication ---
        // A = [[1,2],[3,4]], B = [[5,6],[7,8]] => C = [[19,22],[43,50]]
        spi_write(ADDR_A00, 8'sd1);
        spi_write(ADDR_A01, 8'sd2);
        spi_write(ADDR_A10, 8'sd3);
        spi_write(ADDR_A11, 8'sd4);
        spi_write(ADDR_B00, 8'sd5);
        spi_write(ADDR_B01, 8'sd6);
        spi_write(ADDR_B10, 8'sd7);
        spi_write(ADDR_B11, 8'sd8);
        spi_write(ADDR_BIAS0, 8'sd0);
        spi_write(ADDR_BIAS1, 8'sd0);
        spi_write(ADDR_CTRL, 8'b0100_0001); // ACC_CLEAR=1, START=1
        wait_clks(20);

        spi_read(ADDR_Y00, y00); check_eq("T2_Y00", $signed(y00), 19);
        spi_read(ADDR_Y01, y01); check_eq("T2_Y01", $signed(y01), 22);
        spi_read(ADDR_Y10, y10); check_eq("T2_Y10", $signed(y10), 43);
        spi_read(ADDR_Y11, y11); check_eq("T2_Y11", $signed(y11), 50);
        check_eq("T2_done_pin", {31'd0, tb_done}, 1);
        check_eq("T2_busy_pin", {31'd0, tb_busy}, 0);
        check_eq("T2_irq_n_pin", {31'd0, tb_irq_n}, 0);

        // Check parallel uo_out mux
        tb_out_sel = 2'd3;
        wait_clks(2);
        check_eq("T2_parallel_Y11", $signed(uo_out), 50);
        tb_out_sel = 2'd0;

        // --- TEST 3: Signed Negative + Per-Channel Bias + ReLU ---
        // A = [[-3,4],[2,-5]], B = [[6,-2],[-1,3]], Bias = [5, -10]
        // Linear = [[-17, 8], [22, -29]]; ReLU = [[0, 8], [22, 0]]
        spi_write(ADDR_A00, -8'sd3);
        spi_write(ADDR_A01, 8'sd4);
        spi_write(ADDR_A10, 8'sd2);
        spi_write(ADDR_A11, -8'sd5);
        spi_write(ADDR_B00, 8'sd6);
        spi_write(ADDR_B01, -8'sd2);
        spi_write(ADDR_B10, -8'sd1);
        spi_write(ADDR_B11, 8'sd3);
        spi_write(ADDR_BIAS0, 8'sd5);
        spi_write(ADDR_BIAS1, -8'sd10);
        spi_write(ADDR_CTRL, 8'b0100_0001); // Linear
        wait_clks(20);

        spi_read(ADDR_Y00, y00); check_eq("T3_lin_Y00", $signed(y00), -17);
        spi_read(ADDR_Y01, y01); check_eq("T3_lin_Y01", $signed(y01), 8);
        spi_read(ADDR_Y10, y10); check_eq("T3_lin_Y10", $signed(y10), 22);
        spi_read(ADDR_Y11, y11); check_eq("T3_lin_Y11", $signed(y11), -29);

        spi_write(ADDR_CTRL, 8'b0100_0011); // RELU_EN=1
        wait_clks(20);
        spi_read(ADDR_Y00, y00); check_eq("T3_relu_Y00", $signed(y00), 0);
        spi_read(ADDR_Y01, y01); check_eq("T3_relu_Y01", $signed(y01), 8);
        spi_read(ADDR_Y10, y10); check_eq("T3_relu_Y10", $signed(y10), 22);
        spi_read(ADDR_Y11, y11); check_eq("T3_relu_Y11", $signed(y11), 0);

        // --- TEST 4: Quantization Shift=3 + Round-Half-Up ---
        // A=[[10,20],[-15,30]], B=[[12,-8],[6,14]], Bias=[4,-4]
        // Sum=[[244,196],[4,536]] => (Sum+4)>>>3 = [[31,25],[1,67]]
        spi_write(ADDR_A00, 8'sd10);
        spi_write(ADDR_A01, 8'sd20);
        spi_write(ADDR_A10, -8'sd15);
        spi_write(ADDR_A11, 8'sd30);
        spi_write(ADDR_B00, 8'sd12);
        spi_write(ADDR_B01, -8'sd8);
        spi_write(ADDR_B10, 8'sd6);
        spi_write(ADDR_B11, 8'sd14);
        spi_write(ADDR_BIAS0, 8'sd4);
        spi_write(ADDR_BIAS1, -8'sd4);
        spi_write(ADDR_CTRL, 8'b0110_1101); // ACC_CLEAR=1, ROUND=1, SHIFT=3, RELU=0, START=1
        wait_clks(20);

        spi_read(ADDR_Y00, y00); check_eq("T4_q_Y00", $signed(y00), 31);
        spi_read(ADDR_Y01, y01); check_eq("T4_q_Y01", $signed(y01), 25);
        spi_read(ADDR_Y10, y10); check_eq("T4_q_Y10", $signed(y10), 1);
        spi_read(ADDR_Y11, y11); check_eq("T4_q_Y11", $signed(y11), 67);
        check_eq("T4_sat_flag", {31'd0, tb_sat_flag}, 0);

        // --- TEST 5: INT8 Saturation Clamp & Debug Mode ---
        // A=[[127,127],[-128,-128]], B=[[10,-10],[10,-10]] => [[2540,-2540],[-2560,2560]]
        spi_write(ADDR_A00, 8'sd127);
        spi_write(ADDR_A01, 8'sd127);
        spi_write(ADDR_A10, -8'sd128);
        spi_write(ADDR_A11, -8'sd128);
        spi_write(ADDR_B00, 8'sd10);
        spi_write(ADDR_B01, -8'sd10);
        spi_write(ADDR_B10, 8'sd10);
        spi_write(ADDR_B11, -8'sd10);
        spi_write(ADDR_BIAS0, 8'sd0);
        spi_write(ADDR_BIAS1, 8'sd0);
        spi_write(ADDR_CTRL, 8'b0100_0001);
        wait_clks(20);

        spi_read(ADDR_Y00, y00); check_eq("T5_sat_Y00", $signed(y00), 127);
        spi_read(ADDR_Y01, y01); check_eq("T5_sat_Y01", $signed(y01), -128);
        spi_read(ADDR_Y10, y10); check_eq("T5_sat_Y10", $signed(y10), -128);
        spi_read(ADDR_Y11, y11); check_eq("T5_sat_Y11", $signed(y11), 127);
        check_eq("T5_sat_flag", {31'd0, tb_sat_flag}, 1);

        // Check debug_mode=1 (ACC00 LSB of 2540 = 0x09EC => 0xEC = 236)
        tb_out_sel    = 2'd0;
        tb_debug_mode = 1'b1;
        wait_clks(2);
        check_eq("T5_debug_ACC00_LSB", {24'd0, uo_out}, 32'hEC);
        tb_debug_mode = 1'b0;

        // --- TEST 6: Multi-Tile GEMM Accumulation (ACC_CLEAR=0) ---
        // Tile 1: [[1,2],[3,4]] * [[2,0],[1,3]] = [[4,6],[10,12]]
        spi_write(ADDR_A00, 8'sd1);
        spi_write(ADDR_A01, 8'sd2);
        spi_write(ADDR_A10, 8'sd3);
        spi_write(ADDR_A11, 8'sd4);
        spi_write(ADDR_B00, 8'sd2);
        spi_write(ADDR_B01, 8'sd0);
        spi_write(ADDR_B10, 8'sd1);
        spi_write(ADDR_B11, 8'sd3);
        spi_write(ADDR_CTRL, 8'b0100_0001); // ACC_CLEAR=1
        wait_clks(20);

        // Tile 2: [[5,-1],[2,1]] * [[3,2],[4,-2]] = [[11,12],[10,2]]
        // Total = [[15,18],[20,14]]
        spi_write(ADDR_A00, 8'sd5);
        spi_write(ADDR_A01, -8'sd1);
        spi_write(ADDR_A10, 8'sd2);
        spi_write(ADDR_A11, 8'sd1);
        spi_write(ADDR_B00, 8'sd3);
        spi_write(ADDR_B01, 8'sd2);
        spi_write(ADDR_B10, 8'sd4);
        spi_write(ADDR_B11, -8'sd2);
        spi_write(ADDR_CTRL, 8'b0000_0001); // ACC_CLEAR=0 (accumulate!)
        wait_clks(20);

        spi_read(ADDR_Y00, y00); check_eq("T6_tile_Y00", $signed(y00), 15);
        spi_read(ADDR_Y01, y01); check_eq("T6_tile_Y01", $signed(y01), 18);
        spi_read(ADDR_Y10, y10); check_eq("T6_tile_Y10", $signed(y10), 20);
        spi_read(ADDR_Y11, y11); check_eq("T6_tile_Y11", $signed(y11), 14);

        // --- TEST 7: External Hardware Trigger + Soft Reset ---
        spi_write(ADDR_A00, 8'sd2);
        spi_write(ADDR_A01, 8'sd1);
        spi_write(ADDR_A10, 8'sd0);
        spi_write(ADDR_A11, 8'sd3);
        spi_write(ADDR_B00, 8'sd4);
        spi_write(ADDR_B01, 8'sd5);
        spi_write(ADDR_B10, 8'sd6);
        spi_write(ADDR_B11, 8'sd7);
        spi_write(ADDR_CTRL, 8'b0100_0000); // ACC_CLEAR=1, START=0
        tb_start_ext = 1'b1;
        wait_clks(4);
        tb_start_ext = 1'b0;
        wait_clks(20);

        spi_read(ADDR_Y00, y00); check_eq("T7_ext_Y00", $signed(y00), 14);
        spi_read(ADDR_Y01, y01); check_eq("T7_ext_Y01", $signed(y01), 17);
        spi_read(ADDR_Y10, y10); check_eq("T7_ext_Y10", $signed(y10), 18);
        spi_read(ADDR_Y11, y11); check_eq("T7_ext_Y11", $signed(y11), 21);

        // Soft reset
        spi_write(ADDR_CTRL, 8'b1000_0000);
        wait_clks(4);
        spi_read(ADDR_STATUS, rd_val); check_eq("T7_softrst_STATUS", {24'd0, rd_val}, 32'h10);
        spi_read(ADDR_Y00, y00);       check_eq("T7_softrst_Y00", {24'd0, y00}, 0);

        $display("============================================================");
        $display("  SUMMARY: %0d PASSED, %0d FAILED", pass_cnt, fail_cnt);
        $display("============================================================");

        if (fail_cnt != 0) begin
            $fatal(1, "Verification failed with %0d errors!", fail_cnt);
        end
        $finish;
    end

endmodule

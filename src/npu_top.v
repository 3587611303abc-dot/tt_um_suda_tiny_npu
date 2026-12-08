/*
 * Copyright (c) 2026 Soochow University IC Engineering Course Project
 * SPDX-License-Identifier: Apache-2.0
 *
 * Module: npu_top (TinyNPU-Pro v2.0 — Programmable Multi-Op Edge AI SoC Core)
 * Description:
 *   Integrates:
 *     - 32 x 8-bit extended register file (0x00..0x1F)
 *     - Dual Weight Banks (Bank 0 + Bank 1) for autonomous 2-layer NN execution
 *     - 8 x 16-bit on-chip Instruction Memory (IMEM) & Micro-Sequencer
 *       ISA: NOP(0), EXEC_OP(1), MOV_Y_TO_A(2), CLEAR_ACC(3), SWAP_A_TRANS(4), HALT(7)
 *     - 2-stage pipelined 2x2 Dual-Mode Systolic/Hadamard Array
 *     - 4-mode Activation & Rounding Quantization Post-Processor
 *     - 2x2 Spatial MaxPool2d / AvgPool2d + 4-way Signed ArgMax Classifier
 *     - 16-bit Hardware Performance Cycle Counter + Hardware CRC-8 (0x07)
 */

`default_nettype none

module npu_top (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       spi_sclk,
    input  wire       spi_mosi,
    input  wire       spi_cs_n,
    output wire       spi_miso,
    input  wire       start_ext,
    input  wire       relu_en_pin,
    input  wire [1:0] out_sel,
    input  wire       debug_mode,
    output reg  [7:0] data_out,
    output wire       busy,
    output wire       done,
    output wire       sat_flag,
    output wire       irq_n
);

    // Extended 5-bit register addresses (0x00..0x1F)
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

    localparam [3:0] HW_VERSION       = 4'h2;
    localparam [7:0] CHIP_ID_VAL      = 8'hA2;

    // Micro-sequencer opcodes
    localparam [2:0] OPC_NOP          = 3'b000;
    localparam [2:0] OPC_EXEC_OP      = 3'b001;
    localparam [2:0] OPC_MOV_Y_TO_A   = 3'b010;
    localparam [2:0] OPC_CLEAR_ACC    = 3'b011;
    localparam [2:0] OPC_SWAP_A_TRANS = 3'b100;
    localparam [2:0] OPC_HALT         = 3'b111;

    // Compute op_mode encoding
    localparam [1:0] OP_GEMM          = 2'b00;
    localparam [1:0] OP_HADAMARD      = 2'b01;
    localparam [1:0] OP_MAXPOOL       = 2'b10;
    localparam [1:0] OP_AVGPOOL       = 2'b11;

    // Unified controller FSM states
    localparam [2:0] S_IDLE           = 3'd0;
    localparam [2:0] S_FETCH          = 3'd1;
    localparam [2:0] S_CLEAR          = 3'd2;
    localparam [2:0] S_RUN            = 3'd3;
    localparam [2:0] S_POST           = 3'd4;
    localparam [2:0] S_POOL           = 3'd5;

    // SPI slave instance
    wire       reg_we;
    wire [4:0] reg_waddr;
    wire [7:0] reg_wdata;
    wire [4:0] reg_raddr;
    reg  [7:0] reg_rdata;

    spi_slave u_spi_slave (
        .clk       (clk),
        .rst_n     (rst_n),
        .spi_sclk  (spi_sclk),
        .spi_mosi  (spi_mosi),
        .spi_cs_n  (spi_cs_n),
        .spi_miso  (spi_miso),
        .reg_we    (reg_we),
        .reg_waddr (reg_waddr),
        .reg_wdata (reg_wdata),
        .reg_raddr (reg_raddr),
        .reg_rdata (reg_rdata)
    );

    // Synchronize external start button/pin
    reg [2:0] start_ext_sync;
    wire      start_ext_rise = (start_ext_sync[2:1] == 2'b01);

    // Configuration registers (host-writable)
    reg       cfg_relu_en;
    reg [2:0] cfg_shift_amt;
    reg       cfg_round_en;
    reg       cfg_acc_clear;
    reg [1:0] cfg_op_mode;
    reg [1:0] cfg_act_mode;
    reg       cfg_bias_en;
    reg       cfg_wbank_sel;

    // Active execution registers (loaded from either cfg_* or fetched micro-instruction)
    reg [1:0] act_op_mode;
    reg [1:0] act_act_mode;
    reg [2:0] act_shift_amt;
    reg       act_round_en;
    reg       act_bias_en;
    reg       act_wbank_sel;

    // Data registers: Matrix A, Dual Weight Banks B0/B1, Channel Bias, Output Y
    reg signed [7:0] a00_reg, a01_reg, a10_reg, a11_reg;
    reg signed [7:0] b0_00_reg, b0_01_reg, b0_10_reg, b0_11_reg;
    reg signed [7:0] b1_00_reg, b1_01_reg, b1_10_reg, b1_11_reg;
    reg signed [7:0] bias0_reg, bias1_reg;
    reg signed [7:0] y00_reg, y01_reg, y10_reg, y11_reg;

    // 8 x 16-bit On-Chip Instruction Memory (IMEM) for Autonomous Micro-Sequencer
    reg [15:0] imem [0:7];
    reg [2:0]  imem_wptr;
    reg [7:0]  imem_wlo_reg;
    reg [2:0]  pc_reg;
    reg        seq_active;
    reg        seq_done_reg;

    // Status, profiling & pooling registers
    reg [2:0]  state;
    reg [2:0]  step_cnt;
    reg        done_reg;
    reg        sat_reg;
    reg        acc_valid_reg;
    reg [15:0] perf_cnt;
    reg [3:0]  exec_count;
    reg signed [7:0] pool_max_reg;
    reg signed [7:0] pool_avg_reg;
    reg [1:0]        pool_argmax_reg;

    wire soft_rst_req     = reg_we && (reg_waddr == ADDR_CTRL)   && reg_wdata[7];
    wire spi_start_single = reg_we && (reg_waddr == ADDR_CTRL)   && reg_wdata[0] && !reg_wdata[7];
    wire spi_start_seq    = reg_we && (reg_waddr == ADDR_OP_CFG) && reg_wdata[7];
    wire single_req       = spi_start_single || start_ext_rise;

    // Effective immediate CTRL bits when single-op starts on the same write cycle
    wire       imm_acc_clear = (reg_we && (reg_waddr == ADDR_CTRL)) ? reg_wdata[6]   : cfg_acc_clear;
    wire       imm_round_en  = (reg_we && (reg_waddr == ADDR_CTRL)) ? reg_wdata[5]   : cfg_round_en;
    wire [2:0] imm_shift_amt = (reg_we && (reg_waddr == ADDR_CTRL)) ? reg_wdata[4:2] : cfg_shift_amt;
    wire       imm_relu_en   = (reg_we && (reg_waddr == ADDR_CTRL)) ? reg_wdata[1]   : cfg_relu_en;

    // Select active weight bank B0 vs B1
    wire signed [7:0] b_sel_00 = act_wbank_sel ? b1_00_reg : b0_00_reg;
    wire signed [7:0] b_sel_01 = act_wbank_sel ? b1_01_reg : b0_01_reg;
    wire signed [7:0] b_sel_10 = act_wbank_sel ? b1_10_reg : b0_10_reg;
    wire signed [7:0] b_sel_11 = act_wbank_sel ? b1_11_reg : b0_11_reg;

    // Pipelined Dual-Mode 2x2 Array control:
    //   GEMM (op=00):     feed on step 0..3 (arr_en=1), drain pipeline on step 4 (arr_en=0)
    //   Hadamard (op=01): feed on step 0    (arr_en=1), drain pipeline on step 1 (arr_en=0)
    wire arr_hadamard = (act_op_mode == OP_HADAMARD);
    wire arr_clear    = (state == S_CLEAR) || soft_rst_req;
    wire arr_en       = (state == S_RUN) && (arr_hadamard ? (step_cnt == 3'd0) : (step_cnt < 3'd4));
    wire [2:0] run_last_step = arr_hadamard ? 3'd1 : 3'd4;

    wire signed [19:0] acc00, acc01, acc10, acc11;

    systolic_array_2x2 u_systolic (
        .clk           (clk),
        .rst_n         (rst_n),
        .clear_acc     (arr_clear),
        .en            (arr_en),
        .hadamard_mode (arr_hadamard),
        .run_step      (step_cnt[1:0]),
        .a00           (a00_reg),
        .a01           (a01_reg),
        .a10           (a10_reg),
        .a11           (a11_reg),
        .b00           (b_sel_00),
        .b01           (b_sel_01),
        .b10           (b_sel_10),
        .b11           (b_sel_11),
        .acc00         (acc00),
        .acc01         (acc01),
        .acc10         (acc10),
        .acc11         (acc11)
    );

    // Shared 4-mode Post-Processing Pipeline
    reg  signed [19:0] pp_acc_in;
    reg  signed [7:0]  pp_bias_in;
    wire signed [7:0]  pp_y_out;
    wire               pp_sat_out;

    // Hardware relu_en_pin overrides Linear (00) to ReLU (01)
    wire [1:0] eff_act_mode = (relu_en_pin && (act_act_mode == 2'b00)) ? 2'b01 : act_act_mode;

    always @(*) begin
        case (step_cnt[1:0])
            2'd0: begin pp_acc_in = acc00; pp_bias_in = bias0_reg; end
            2'd1: begin pp_acc_in = acc01; pp_bias_in = bias1_reg; end
            2'd2: begin pp_acc_in = acc10; pp_bias_in = bias0_reg; end
            default: begin pp_acc_in = acc11; pp_bias_in = bias1_reg; end
        endcase
    end

    post_proc u_post_proc (
        .acc_in    (pp_acc_in),
        .bias_in   (pp_bias_in),
        .bias_en   (act_bias_en),
        .shift_amt (act_shift_amt),
        .round_en  (act_round_en),
        .act_mode  (eff_act_mode),
        .y_out     (pp_y_out),
        .sat_out   (pp_sat_out)
    );

    // 2x2 Spatial Pool & ArgMax unit on matrix A (for OP_MAXPOOL / OP_AVGPOOL)
    wire signed [7:0] a_pool_max;
    wire signed [7:0] a_pool_min;
    wire signed [7:0] a_pool_avg;
    wire        [7:0] a_pool_l1;
    wire        [1:0] a_argmax;

    pool_argmax_unit u_pool_a (
        .x0       (a00_reg),
        .x1       (a01_reg),
        .x2       (a10_reg),
        .x3       (a11_reg),
        .pool_max (a_pool_max),
        .pool_min (a_pool_min),
        .pool_avg (a_pool_avg),
        .pool_l1  (a_pool_l1),
        .argmax   (a_argmax)
    );

    // Real-time 4-way ArgMax classifier over final quantized outputs Y00..Y11
    wire signed [7:0] y_max_unused;
    wire signed [7:0] y_min_unused;
    wire signed [7:0] y_avg_unused;
    wire        [7:0] y_l1_unused;
    wire        [1:0] y_argmax;

    pool_argmax_unit u_argmax_y (
        .x0       (y00_reg),
        .x1       (y01_reg),
        .x2       (y10_reg),
        .x3       (y11_reg),
        .pool_max (y_max_unused),
        .pool_min (y_min_unused),
        .pool_avg (y_avg_unused),
        .pool_l1  (y_l1_unused),
        .argmax   (y_argmax)
    );

    // Hardware CRC-8 over {Y00, Y01, Y10, Y11}
    wire [7:0] crc8_val;
    crc8_unit u_crc8 (
        .d0      (y00_reg),
        .d1      (y01_reg),
        .d2      (y10_reg),
        .d3      (y11_reg),
        .crc_out (crc8_val)
    );

    // Current fetched micro-instruction
    wire [15:0] cur_instr = imem[pc_reg];
    wire [2:0]  cur_opc   = cur_instr[15:13];

    // Status outputs
    assign busy     = (state != S_IDLE);
    assign done     = done_reg;
    assign sat_flag = sat_reg;
    assign irq_n    = ~done_reg;

    // Extended 32-register SPI read mux
    always @(*) begin
        case (reg_raddr)
            ADDR_CTRL:        reg_rdata = {1'b0, cfg_acc_clear, cfg_round_en, cfg_shift_amt, cfg_relu_en, 1'b0};
            ADDR_STATUS:      reg_rdata = {HW_VERSION, acc_valid_reg, sat_reg, done_reg, busy};
            ADDR_OP_CFG:      reg_rdata = {1'b0, seq_done_reg, cfg_wbank_sel, cfg_bias_en, cfg_act_mode, cfg_op_mode};
            ADDR_SEQ_STATUS:  reg_rdata = {pc_reg, imem_wptr, seq_done_reg, seq_active};
            ADDR_A00:         reg_rdata = a00_reg;
            ADDR_A01:         reg_rdata = a01_reg;
            ADDR_A10:         reg_rdata = a10_reg;
            ADDR_A11:         reg_rdata = a11_reg;
            ADDR_B0_00:       reg_rdata = b0_00_reg;
            ADDR_B0_01:       reg_rdata = b0_01_reg;
            ADDR_B0_10:       reg_rdata = b0_10_reg;
            ADDR_B0_11:       reg_rdata = b0_11_reg;
            ADDR_BIAS0:       reg_rdata = bias0_reg;
            ADDR_BIAS1:       reg_rdata = bias1_reg;
            ADDR_Y00:         reg_rdata = y00_reg;
            ADDR_Y01:         reg_rdata = y01_reg;
            ADDR_Y10:         reg_rdata = y10_reg;
            ADDR_Y11:         reg_rdata = y11_reg;
            ADDR_PERF_LO:     reg_rdata = perf_cnt[7:0];
            ADDR_PERF_HI:     reg_rdata = perf_cnt[15:8];
            ADDR_CRC8:        reg_rdata = crc8_val;
            ADDR_ARGMAX_STAT: reg_rdata = {y_argmax, pool_argmax_reg, exec_count};
            ADDR_IMEM_WPTR:   reg_rdata = {5'b00000, imem_wptr};
            ADDR_IMEM_WLO:    reg_rdata = imem_wlo_reg;
            ADDR_IMEM_WHI:    reg_rdata = cur_instr[15:8];
            ADDR_B1_00:       reg_rdata = b1_00_reg;
            ADDR_B1_01:       reg_rdata = b1_01_reg;
            ADDR_B1_10:       reg_rdata = b1_10_reg;
            ADDR_B1_11:       reg_rdata = b1_11_reg;
            ADDR_POOL_MAX:    reg_rdata = pool_max_reg;
            ADDR_POOL_AVG:    reg_rdata = pool_avg_reg;
            ADDR_CHIP_ID:     reg_rdata = CHIP_ID_VAL;
            default:          reg_rdata = 8'h00;
        endcase
    end

    // Parallel output mux (uo_out)
    always @(*) begin
        if (!debug_mode) begin
            case (out_sel)
                2'd0: data_out = y00_reg;
                2'd1: data_out = y01_reg;
                2'd2: data_out = y10_reg;
                2'd3: data_out = y11_reg;
            endcase
        end else begin
            case (out_sel)
                2'd0: data_out = acc00[7:0];
                2'd1: data_out = acc01[7:0];
                2'd2: data_out = crc8_val;
                2'd3: data_out = perf_cnt[7:0];
            endcase
        end
    end

    integer k;

    // Main sequential logic: Registers, IMEM, Performance Counter, and Unified FSM
    always @(posedge clk) begin
        if (!rst_n) begin
            start_ext_sync  <= 3'b000;
            cfg_relu_en     <= 1'b0;
            cfg_shift_amt   <= 3'd0;
            cfg_round_en    <= 1'b0;
            cfg_acc_clear   <= 1'b1;
            cfg_op_mode     <= OP_GEMM;
            cfg_act_mode    <= 2'b00;
            cfg_bias_en     <= 1'b1;
            cfg_wbank_sel   <= 1'b0;

            act_op_mode     <= OP_GEMM;
            act_act_mode    <= 2'b00;
            act_shift_amt   <= 3'd0;
            act_round_en    <= 1'b0;
            act_bias_en     <= 1'b1;
            act_wbank_sel   <= 1'b0;

            a00_reg         <= 8'sd0; a01_reg <= 8'sd0; a10_reg <= 8'sd0; a11_reg <= 8'sd0;
            b0_00_reg       <= 8'sd0; b0_01_reg <= 8'sd0; b0_10_reg <= 8'sd0; b0_11_reg <= 8'sd0;
            b1_00_reg       <= 8'sd0; b1_01_reg <= 8'sd0; b1_10_reg <= 8'sd0; b1_11_reg <= 8'sd0;
            bias0_reg       <= 8'sd0; bias1_reg <= 8'sd0;
            y00_reg         <= 8'sd0; y01_reg <= 8'sd0; y10_reg <= 8'sd0; y11_reg <= 8'sd0;

            for (k = 0; k < 8; k = k + 1) begin
                imem[k] <= 16'hE000; // Default HALT instruction
            end
            imem_wptr       <= 3'd0;
            imem_wlo_reg    <= 8'd0;
            pc_reg          <= 3'd0;
            seq_active      <= 1'b0;
            seq_done_reg    <= 1'b0;

            state           <= S_IDLE;
            step_cnt        <= 3'd0;
            done_reg        <= 1'b0;
            sat_reg         <= 1'b0;
            acc_valid_reg   <= 1'b0;
            perf_cnt        <= 16'd0;
            exec_count      <= 4'd0;
            pool_max_reg    <= 8'sd0;
            pool_avg_reg    <= 8'sd0;
            pool_argmax_reg <= 2'd0;
        end else begin
            start_ext_sync <= {start_ext_sync[1:0], start_ext};

            // Increment hardware performance cycle counter whenever active
            if (state != S_IDLE) begin
                perf_cnt <= perf_cnt + 16'd1;
            end

            // Host SPI Register Writes
            if (reg_we) begin
                case (reg_waddr)
                    ADDR_CTRL: begin
                        if (reg_wdata[7]) begin
                            cfg_relu_en   <= 1'b0;
                            cfg_shift_amt <= 3'd0;
                            cfg_round_en  <= 1'b0;
                            cfg_acc_clear <= 1'b1;
                            cfg_op_mode   <= OP_GEMM;
                            cfg_act_mode  <= 2'b00;
                            cfg_bias_en   <= 1'b1;
                            cfg_wbank_sel <= 1'b0;
                        end else begin
                            cfg_relu_en   <= reg_wdata[1];
                            cfg_shift_amt <= reg_wdata[4:2];
                            cfg_round_en  <= reg_wdata[5];
                            cfg_acc_clear <= reg_wdata[6];
                        end
                    end
                    ADDR_OP_CFG: begin
                        if (state == S_IDLE) begin
                            cfg_op_mode   <= reg_wdata[1:0];
                            cfg_act_mode  <= reg_wdata[3:2];
                            cfg_bias_en   <= reg_wdata[4];
                            cfg_wbank_sel <= reg_wdata[5];
                        end
                    end
                    ADDR_A00:       if (state == S_IDLE) a00_reg      <= reg_wdata;
                    ADDR_A01:       if (state == S_IDLE) a01_reg      <= reg_wdata;
                    ADDR_A10:       if (state == S_IDLE) a10_reg      <= reg_wdata;
                    ADDR_A11:       if (state == S_IDLE) a11_reg      <= reg_wdata;
                    ADDR_B0_00:     if (state == S_IDLE) b0_00_reg    <= reg_wdata;
                    ADDR_B0_01:     if (state == S_IDLE) b0_01_reg    <= reg_wdata;
                    ADDR_B0_10:     if (state == S_IDLE) b0_10_reg    <= reg_wdata;
                    ADDR_B0_11:     if (state == S_IDLE) b0_11_reg    <= reg_wdata;
                    ADDR_B1_00:     if (state == S_IDLE) b1_00_reg    <= reg_wdata;
                    ADDR_B1_01:     if (state == S_IDLE) b1_01_reg    <= reg_wdata;
                    ADDR_B1_10:     if (state == S_IDLE) b1_10_reg    <= reg_wdata;
                    ADDR_B1_11:     if (state == S_IDLE) b1_11_reg    <= reg_wdata;
                    ADDR_BIAS0:     if (state == S_IDLE) bias0_reg    <= reg_wdata;
                    ADDR_BIAS1:     if (state == S_IDLE) bias1_reg    <= reg_wdata;
                    ADDR_IMEM_WPTR: if (state == S_IDLE) imem_wptr    <= reg_wdata[2:0];
                    ADDR_IMEM_WLO:  if (state == S_IDLE) imem_wlo_reg <= reg_wdata;
                    ADDR_IMEM_WHI: begin
                        if (state == S_IDLE) begin
                            imem[imem_wptr] <= {reg_wdata, imem_wlo_reg};
                            imem_wptr       <= imem_wptr + 3'd1;
                        end
                    end
                    default: ;
                endcase
            end

            // Unified Controller & Micro-Sequencer FSM
            if (soft_rst_req) begin
                state           <= S_IDLE;
                step_cnt        <= 3'd0;
                done_reg        <= 1'b0;
                sat_reg         <= 1'b0;
                acc_valid_reg   <= 1'b0;
                seq_active      <= 1'b0;
                seq_done_reg    <= 1'b0;
                pc_reg          <= 3'd0;
                perf_cnt        <= 16'd0;
                exec_count      <= 4'd0;
                y00_reg         <= 8'sd0; y01_reg <= 8'sd0; y10_reg <= 8'sd0; y11_reg <= 8'sd0;
                pool_max_reg    <= 8'sd0; pool_avg_reg <= 8'sd0; pool_argmax_reg <= 2'd0;
            end else begin
                case (state)
                    S_IDLE: begin
                        if (spi_start_seq) begin
                            // Launch autonomous micro-program from PC = 0
                            seq_active   <= 1'b1;
                            seq_done_reg <= 1'b0;
                            done_reg     <= 1'b0;
                            sat_reg      <= 1'b0;
                            pc_reg       <= 3'd0;
                            perf_cnt     <= 16'd0;
                            exec_count   <= 4'd0;
                            state        <= S_FETCH;
                        end else if (single_req) begin
                            // Launch single-shot operation using CTRL + OP_CFG registers
                            seq_active    <= 1'b0;
                            done_reg      <= 1'b0;
                            sat_reg       <= 1'b0;
                            perf_cnt      <= 16'd0;
                            step_cnt      <= 3'd0;
                            act_op_mode   <= cfg_op_mode;
                            act_act_mode  <= (imm_relu_en && (cfg_act_mode == 2'b00)) ? 2'b01 : cfg_act_mode;
                            act_shift_amt <= imm_shift_amt;
                            act_round_en  <= imm_round_en;
                            act_bias_en   <= cfg_bias_en;
                            act_wbank_sel <= cfg_wbank_sel;
                            if ((cfg_op_mode == OP_MAXPOOL) || (cfg_op_mode == OP_AVGPOOL)) begin
                                state <= S_POOL;
                            end else if (imm_acc_clear) begin
                                state <= S_CLEAR;
                            end else begin
                                state <= S_RUN;
                            end
                        end
                    end

                    S_FETCH: begin
                        // Decode & dispatch current 16-bit micro-instruction at imem[pc_reg]
                        case (cur_opc)
                            OPC_NOP: begin
                                pc_reg <= pc_reg + 3'd1;
                                if (pc_reg == 3'd7) begin
                                    seq_active   <= 1'b0;
                                    seq_done_reg <= 1'b1;
                                    done_reg     <= 1'b1;
                                    state        <= S_IDLE;
                                end
                            end

                            OPC_MOV_Y_TO_A: begin
                                // On-chip Ping-Pong tensor feedback: Y -> A in 1 clock cycle
                                a00_reg    <= y00_reg;
                                a01_reg    <= y01_reg;
                                a10_reg    <= y10_reg;
                                a11_reg    <= y11_reg;
                                exec_count <= exec_count + 4'd1;
                                pc_reg     <= pc_reg + 3'd1;
                                if (pc_reg == 3'd7) begin
                                    seq_active   <= 1'b0;
                                    seq_done_reg <= 1'b1;
                                    done_reg     <= 1'b1;
                                    state        <= S_IDLE;
                                end
                            end

                            OPC_SWAP_A_TRANS: begin
                                // In-place 2x2 matrix transpose on A (A01 <-> A10)
                                a01_reg    <= a10_reg;
                                a10_reg    <= a01_reg;
                                exec_count <= exec_count + 4'd1;
                                pc_reg     <= pc_reg + 3'd1;
                                if (pc_reg == 3'd7) begin
                                    seq_active   <= 1'b0;
                                    seq_done_reg <= 1'b1;
                                    done_reg     <= 1'b1;
                                    state        <= S_IDLE;
                                end
                            end

                            OPC_CLEAR_ACC: begin
                                // Dedicated accumulator clear instruction
                                step_cnt   <= 3'd7; // Sentinel: return directly to S_FETCH after S_CLEAR
                                exec_count <= exec_count + 4'd1;
                                pc_reg     <= pc_reg + 3'd1;
                                state      <= S_CLEAR;
                            end

                            OPC_EXEC_OP: begin
                                act_op_mode   <= cur_instr[12:11];
                                act_act_mode  <= cur_instr[10:9];
                                act_wbank_sel <= cur_instr[8];
                                act_round_en  <= cur_instr[6];
                                act_shift_amt <= cur_instr[5:3];
                                act_bias_en   <= cur_instr[2];
                                step_cnt      <= 3'd0;
                                pc_reg        <= pc_reg + 3'd1;
                                if ((cur_instr[12:11] == OP_MAXPOOL) || (cur_instr[12:11] == OP_AVGPOOL)) begin
                                    state <= S_POOL;
                                end else if (cur_instr[7]) begin
                                    state <= S_CLEAR;
                                end else begin
                                    state <= S_RUN;
                                end
                            end

                            default: begin
                                // OPC_HALT (3'b111) or invalid opcode safely halts sequencer
                                seq_active   <= 1'b0;
                                seq_done_reg <= 1'b1;
                                done_reg     <= 1'b1;
                                state        <= S_IDLE;
                            end
                        endcase
                    end

                    S_CLEAR: begin
                        if (step_cnt == 3'd7) begin
                            // Came from OPC_CLEAR_ACC
                            step_cnt <= 3'd0;
                            if (seq_active && (pc_reg != 3'd0)) begin
                                state <= S_FETCH;
                            end else begin
                                seq_active   <= 1'b0;
                                seq_done_reg <= 1'b1;
                                done_reg     <= 1'b1;
                                state        <= S_IDLE;
                            end
                        end else begin
                            step_cnt <= 3'd0;
                            state    <= S_RUN;
                        end
                    end

                    S_RUN: begin
                        if (step_cnt == run_last_step) begin
                            state         <= S_POST;
                            step_cnt      <= 3'd0;
                            acc_valid_reg <= 1'b1;
                        end else begin
                            step_cnt <= step_cnt + 3'd1;
                        end
                    end

                    S_POST: begin
                        case (step_cnt[1:0])
                            2'd0: y00_reg <= pp_y_out;
                            2'd1: y01_reg <= pp_y_out;
                            2'd2: y10_reg <= pp_y_out;
                            2'd3: y11_reg <= pp_y_out;
                        endcase

                        if (pp_sat_out) begin
                            sat_reg <= 1'b1;
                        end

                        if (step_cnt[1:0] == 2'd3) begin
                            step_cnt   <= 3'd0;
                            exec_count <= exec_count + 4'd1;
                            if (seq_active) begin
                                state <= S_FETCH;
                            end else begin
                                state    <= S_IDLE;
                                done_reg <= 1'b1;
                            end
                        end else begin
                            step_cnt <= step_cnt + 3'd1;
                        end
                    end

                    S_POOL: begin
                        // Latch 2x2 spatial pooling & feature statistics in 1 clock cycle
                        pool_max_reg    <= a_pool_max;
                        pool_avg_reg    <= a_pool_avg;
                        pool_argmax_reg <= a_argmax;
                        if (act_op_mode == OP_MAXPOOL) begin
                            y00_reg <= a_pool_max;
                            y01_reg <= {6'b000000, a_argmax};
                            y10_reg <= a_pool_min;
                            y11_reg <= a_pool_l1;
                        end else begin
                            y00_reg <= a_pool_avg;
                            y01_reg <= a_pool_l1;
                            y10_reg <= a_pool_max;
                            y11_reg <= a_pool_min;
                        end
                        exec_count <= exec_count + 4'd1;
                        if (seq_active) begin
                            state <= S_FETCH;
                        end else begin
                            state    <= S_IDLE;
                            done_reg <= 1'b1;
                        end
                    end

                    default: begin
                        state <= S_IDLE;
                    end
                endcase
            end
        end
    end

    wire _unused = &{y_max_unused, y_min_unused, y_avg_unused, y_l1_unused, cur_instr[1:0], 1'b0};

endmodule

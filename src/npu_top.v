/*
 * Copyright (c) 2026 Soochow University IC Engineering Course Project
 * SPDX-License-Identifier: Apache-2.0
 *
 * Module: npu_top
 * Description:
 *   Top-level controller, register file, 2x2 systolic array, and shared
 *   post-processing pipeline for TinyNPU-2x2.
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

    // Register addresses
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

    localparam [3:0] HW_VERSION  = 4'h1;

    // FSM states
    localparam [1:0] S_IDLE  = 2'd0;
    localparam [1:0] S_CLEAR = 2'd1;
    localparam [1:0] S_RUN   = 2'd2;
    localparam [1:0] S_POST  = 2'd3;

    // SPI slave wires
    wire       reg_we;
    wire [3:0] reg_waddr;
    wire [7:0] reg_wdata;
    wire [3:0] reg_raddr;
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

    // Synchronize external start button/pin (rising edge triggered)
    reg [2:0] start_ext_sync;
    wire      start_ext_rise = (start_ext_sync[2:1] == 2'b01);

    // Configuration registers
    reg       cfg_relu_en;
    reg [2:0] cfg_shift_amt;
    reg       cfg_round_en;
    reg       cfg_acc_clear;

    // Matrix A, B and Bias registers (signed INT8)
    reg signed [7:0] a00_reg, a01_reg, a10_reg, a11_reg;
    reg signed [7:0] b00_reg, b01_reg, b10_reg, b11_reg;
    reg signed [7:0] bias0_reg, bias1_reg;

    // Quantized output registers (signed INT8)
    reg signed [7:0] y00_reg, y01_reg, y10_reg, y11_reg;

    // Control FSM & status registers
    reg [1:0] state;
    reg [1:0] step_cnt;
    reg       done_reg;
    reg       sat_reg;
    reg       acc_valid_reg;

    wire soft_rst_req  = reg_we && (reg_waddr == ADDR_CTRL) && reg_wdata[7];
    wire spi_start_req = reg_we && (reg_waddr == ADDR_CTRL) && reg_wdata[0] && !reg_wdata[7];
    wire start_req     = spi_start_req || start_ext_rise;

    // When SPI writes CTRL with START=1 in the same transaction, use the incoming ACC_CLEAR bit immediately
    wire effective_acc_clear = (reg_we && (reg_waddr == ADDR_CTRL)) ? reg_wdata[6] : cfg_acc_clear;

    // Systolic array signals
    wire               arr_clear = (state == S_CLEAR) || soft_rst_req;
    wire               arr_en    = (state == S_RUN);
    wire signed [19:0] acc00, acc01, acc10, acc11;

    systolic_array_2x2 u_systolic (
        .clk       (clk),
        .rst_n     (rst_n),
        .clear_acc (arr_clear),
        .en        (arr_en),
        .run_step  (step_cnt),
        .a00       (a00_reg),
        .a01       (a01_reg),
        .a10       (a10_reg),
        .a11       (a11_reg),
        .b00       (b00_reg),
        .b01       (b01_reg),
        .b10       (b10_reg),
        .b11       (b11_reg),
        .acc00     (acc00),
        .acc01     (acc01),
        .acc10     (acc10),
        .acc11     (acc11)
    );

    // Shared post-processing mux (processes C00, C01, C10, C11 over 4 cycles in S_POST)
    reg  signed [19:0] pp_acc_in;
    reg  signed [7:0]  pp_bias_in;
    wire signed [7:0]  pp_y_out;
    wire               pp_sat_out;
    wire               eff_relu_en = cfg_relu_en || relu_en_pin;

    always @(*) begin
        case (step_cnt)
            2'd0: begin
                pp_acc_in  = acc00;
                pp_bias_in = bias0_reg;
            end
            2'd1: begin
                pp_acc_in  = acc01;
                pp_bias_in = bias1_reg;
            end
            2'd2: begin
                pp_acc_in  = acc10;
                pp_bias_in = bias0_reg;
            end
            default: begin
                pp_acc_in  = acc11;
                pp_bias_in = bias1_reg;
            end
        endcase
    end

    post_proc u_post_proc (
        .acc_in    (pp_acc_in),
        .bias_in   (pp_bias_in),
        .shift_amt (cfg_shift_amt),
        .round_en  (cfg_round_en),
        .relu_en   (eff_relu_en),
        .y_out     (pp_y_out),
        .sat_out   (pp_sat_out)
    );

    // Status outputs
    assign busy     = (state != S_IDLE);
    assign done     = done_reg;
    assign sat_flag = sat_reg;
    assign irq_n    = ~done_reg;

    // SPI register read mux
    always @(*) begin
        case (reg_raddr)
            ADDR_CTRL:   reg_rdata = {1'b0, cfg_acc_clear, cfg_round_en, cfg_shift_amt, cfg_relu_en, 1'b0};
            ADDR_STATUS: reg_rdata = {HW_VERSION, acc_valid_reg, sat_reg, done_reg, busy};
            ADDR_A00:    reg_rdata = a00_reg;
            ADDR_A01:    reg_rdata = a01_reg;
            ADDR_A10:    reg_rdata = a10_reg;
            ADDR_A11:    reg_rdata = a11_reg;
            ADDR_B00:    reg_rdata = b00_reg;
            ADDR_B01:    reg_rdata = b01_reg;
            ADDR_B10:    reg_rdata = b10_reg;
            ADDR_B11:    reg_rdata = b11_reg;
            ADDR_BIAS0:  reg_rdata = bias0_reg;
            ADDR_BIAS1:  reg_rdata = bias1_reg;
            ADDR_Y00:    reg_rdata = y00_reg;
            ADDR_Y01:    reg_rdata = y01_reg;
            ADDR_Y10:    reg_rdata = y10_reg;
            ADDR_Y11:    reg_rdata = y11_reg;
            default:     reg_rdata = 8'h00;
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
                2'd2: data_out = acc10[7:0];
                2'd3: data_out = acc11[7:0];
            endcase
        end
    end

    // Main sequential logic: Register writes + Control FSM
    always @(posedge clk) begin
        if (!rst_n) begin
            start_ext_sync <= 3'b000;
            cfg_relu_en    <= 1'b0;
            cfg_shift_amt  <= 3'd0;
            cfg_round_en   <= 1'b0;
            cfg_acc_clear  <= 1'b1;
            a00_reg        <= 8'sd0;
            a01_reg        <= 8'sd0;
            a10_reg        <= 8'sd0;
            a11_reg        <= 8'sd0;
            b00_reg        <= 8'sd0;
            b01_reg        <= 8'sd0;
            b10_reg        <= 8'sd0;
            b11_reg        <= 8'sd0;
            bias0_reg      <= 8'sd0;
            bias1_reg      <= 8'sd0;
            y00_reg        <= 8'sd0;
            y01_reg        <= 8'sd0;
            y10_reg        <= 8'sd0;
            y11_reg        <= 8'sd0;
            state          <= S_IDLE;
            step_cnt       <= 2'd0;
            done_reg       <= 1'b0;
            sat_reg        <= 1'b0;
            acc_valid_reg  <= 1'b0;
        end else begin
            start_ext_sync <= {start_ext_sync[1:0], start_ext};

            // SPI register writes (matrix/config updates allowed when idle, CTRL soft_rst always allowed)
            if (reg_we) begin
                case (reg_waddr)
                    ADDR_CTRL: begin
                        if (reg_wdata[7]) begin
                            // Soft reset restores default config and clears outputs/flags
                            cfg_relu_en   <= 1'b0;
                            cfg_shift_amt <= 3'd0;
                            cfg_round_en  <= 1'b0;
                            cfg_acc_clear <= 1'b1;
                        end else begin
                            cfg_relu_en   <= reg_wdata[1];
                            cfg_shift_amt <= reg_wdata[4:2];
                            cfg_round_en  <= reg_wdata[5];
                            cfg_acc_clear <= reg_wdata[6];
                        end
                    end
                    ADDR_A00:   if (state == S_IDLE) a00_reg   <= reg_wdata;
                    ADDR_A01:   if (state == S_IDLE) a01_reg   <= reg_wdata;
                    ADDR_A10:   if (state == S_IDLE) a10_reg   <= reg_wdata;
                    ADDR_A11:   if (state == S_IDLE) a11_reg   <= reg_wdata;
                    ADDR_B00:   if (state == S_IDLE) b00_reg   <= reg_wdata;
                    ADDR_B01:   if (state == S_IDLE) b01_reg   <= reg_wdata;
                    ADDR_B10:   if (state == S_IDLE) b10_reg   <= reg_wdata;
                    ADDR_B11:   if (state == S_IDLE) b11_reg   <= reg_wdata;
                    ADDR_BIAS0: if (state == S_IDLE) bias0_reg <= reg_wdata;
                    ADDR_BIAS1: if (state == S_IDLE) bias1_reg <= reg_wdata;
                    default: ; // Read-only registers ignored
                endcase
            end

            // FSM transitions
            if (soft_rst_req) begin
                state         <= S_IDLE;
                step_cnt      <= 2'd0;
                done_reg      <= 1'b0;
                sat_reg       <= 1'b0;
                acc_valid_reg <= 1'b0;
                y00_reg       <= 8'sd0;
                y01_reg       <= 8'sd0;
                y10_reg       <= 8'sd0;
                y11_reg       <= 8'sd0;
            end else begin
                case (state)
                    S_IDLE: begin
                        if (start_req) begin
                            done_reg <= 1'b0;
                            sat_reg  <= 1'b0;
                            step_cnt <= 2'd0;
                            if (effective_acc_clear) begin
                                state <= S_CLEAR;
                            end else begin
                                state <= S_RUN;
                            end
                        end
                    end

                    S_CLEAR: begin
                        // 1 cycle dedicated to clearing PE accumulators before systolic wavefront
                        state    <= S_RUN;
                        step_cnt <= 2'd0;
                    end

                    S_RUN: begin
                        if (step_cnt == 2'd3) begin
                            state         <= S_POST;
                            step_cnt      <= 2'd0;
                            acc_valid_reg <= 1'b1;
                        end else begin
                            step_cnt <= step_cnt + 2'd1;
                        end
                    end

                    S_POST: begin
                        case (step_cnt)
                            2'd0: y00_reg <= pp_y_out;
                            2'd1: y01_reg <= pp_y_out;
                            2'd2: y10_reg <= pp_y_out;
                            2'd3: y11_reg <= pp_y_out;
                        endcase

                        if (pp_sat_out) begin
                            sat_reg <= 1'b1;
                        end

                        if (step_cnt == 2'd3) begin
                            state    <= S_IDLE;
                            step_cnt <= 2'd0;
                            done_reg <= 1'b1;
                        end else begin
                            step_cnt <= step_cnt + 2'd1;
                        end
                    end
                endcase
            end
        end
    end

endmodule

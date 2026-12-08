/*
 * Copyright (c) 2026 Soochow University IC Engineering Course Project
 * SPDX-License-Identifier: Apache-2.0
 *
 * Module: systolic_array_2x2
 * Description:
 *   2x2 Output-Stationary INT8 Systolic Array with built-in wavefront
 *   skew feeder controlled by run_step[1:0].
 *
 *   Computes C = C_prev + A * B over 4 cycles (run_step = 0, 1, 2, 3):
 *     C00 = A00*B00 + A01*B10
 *     C01 = A00*B01 + A01*B11
 *     C10 = A10*B00 + A11*B10
 *     C11 = A10*B01 + A11*B11
 */

`default_nettype none

module systolic_array_2x2 (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               clear_acc,
    input  wire               en,
    input  wire        [1:0]  run_step,
    input  wire signed [7:0]  a00,
    input  wire signed [7:0]  a01,
    input  wire signed [7:0]  a10,
    input  wire signed [7:0]  a11,
    input  wire signed [7:0]  b00,
    input  wire signed [7:0]  b01,
    input  wire signed [7:0]  b10,
    input  wire signed [7:0]  b11,
    output wire signed [19:0] acc00,
    output wire signed [19:0] acc01,
    output wire signed [19:0] acc10,
    output wire signed [19:0] acc11
);

    // Wavefront skewed edge feeds into the 2x2 array
    reg signed [7:0] a_row0_in;
    reg signed [7:0] a_row1_in;
    reg signed [7:0] b_col0_in;
    reg signed [7:0] b_col1_in;

    always @(*) begin
        a_row0_in = 8'sd0;
        a_row1_in = 8'sd0;
        b_col0_in = 8'sd0;
        b_col1_in = 8'sd0;

        if (en) begin
            case (run_step)
                2'd0: begin
                    a_row0_in = a00;
                    b_col0_in = b00;
                end
                2'd1: begin
                    a_row0_in = a01;
                    a_row1_in = a10;
                    b_col0_in = b10;
                    b_col1_in = b01;
                end
                2'd2: begin
                    a_row1_in = a11;
                    b_col1_in = b11;
                end
                default: begin
                    // step 3: flush final partial product into PE11
                    a_row0_in = 8'sd0;
                    a_row1_in = 8'sd0;
                    b_col0_in = 8'sd0;
                    b_col1_in = 8'sd0;
                end
            endcase
        end
    end

    // Inter-PE systolic wires
    wire signed [7:0] a00_to_01;
    wire signed [7:0] b00_to_10;
    wire signed [7:0] b01_to_11;
    wire signed [7:0] a10_to_11;

    // Unused boundary outputs of rightmost/bottommost PEs
    wire signed [7:0] a01_unused;
    wire signed [7:0] b10_unused;
    wire signed [7:0] a11_unused;
    wire signed [7:0] b11_unused;

    pe_mac u_pe00 (
        .clk       (clk),
        .rst_n     (rst_n),
        .clear_acc (clear_acc),
        .en        (en),
        .a_in      (a_row0_in),
        .b_in      (b_col0_in),
        .a_out     (a00_to_01),
        .b_out     (b00_to_10),
        .acc_out   (acc00)
    );

    pe_mac u_pe01 (
        .clk       (clk),
        .rst_n     (rst_n),
        .clear_acc (clear_acc),
        .en        (en),
        .a_in      (a00_to_01),
        .b_in      (b_col1_in),
        .a_out     (a01_unused),
        .b_out     (b01_to_11),
        .acc_out   (acc01)
    );

    pe_mac u_pe10 (
        .clk       (clk),
        .rst_n     (rst_n),
        .clear_acc (clear_acc),
        .en        (en),
        .a_in      (a_row1_in),
        .b_in      (b00_to_10),
        .a_out     (a10_to_11),
        .b_out     (b10_unused),
        .acc_out   (acc10)
    );

    pe_mac u_pe11 (
        .clk       (clk),
        .rst_n     (rst_n),
        .clear_acc (clear_acc),
        .en        (en),
        .a_in      (a10_to_11),
        .b_in      (b01_to_11),
        .a_out     (a11_unused),
        .b_out     (b11_unused),
        .acc_out   (acc11)
    );

    wire _unused = &{a01_unused, b10_unused, a11_unused, b11_unused, 1'b0};

endmodule

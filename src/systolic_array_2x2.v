/*
 * Copyright (c) 2026 Soochow University IC Engineering Course Project
 * SPDX-License-Identifier: Apache-2.0
 *
 * Module: systolic_array_2x2 (TinyNPU-Pro v2.0 — Dual-Mode Pipelined 2x2 Array)
 * Description:
 *   Supports two hardware arithmetic execution modes:
 *     hadamard_mode = 0: Output-stationary 2x2 Systolic GEMM (C += A * B)
 *                        4 active feed cycles (run_step = 0..3) + 1 pipeline drain cycle.
 *     hadamard_mode = 1: Parallel 2x2 Element-wise Hadamard MAC (Cij += Aij * Bij)
 *                        1 active feed cycle (run_step = 0) + 1 pipeline drain cycle.
 */

`default_nettype none

module systolic_array_2x2 (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               clear_acc,
    input  wire               en,
    input  wire               hadamard_mode,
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

    // Wavefront skewed edge feeds for Systolic GEMM
    reg signed [7:0] a_row0_in;
    reg signed [7:0] a_row1_in;
    reg signed [7:0] b_col0_in;
    reg signed [7:0] b_col1_in;

    always @(*) begin
        a_row0_in = 8'sd0;
        a_row1_in = 8'sd0;
        b_col0_in = 8'sd0;
        b_col1_in = 8'sd0;

        if (en && !hadamard_mode) begin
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

    wire signed [7:0] a01_unused;
    wire signed [7:0] b10_unused;
    wire signed [7:0] a11_unused;
    wire signed [7:0] b11_unused;

    // Select between systolic wavefront inputs and direct Hadamard element-wise inputs
    wire signed [7:0] pe00_a = hadamard_mode ? a00 : a_row0_in;
    wire signed [7:0] pe00_b = hadamard_mode ? b00 : b_col0_in;

    wire signed [7:0] pe01_a = hadamard_mode ? a01 : a00_to_01;
    wire signed [7:0] pe01_b = hadamard_mode ? b01 : b_col1_in;

    wire signed [7:0] pe10_a = hadamard_mode ? a10 : a_row1_in;
    wire signed [7:0] pe10_b = hadamard_mode ? b10 : b00_to_10;

    wire signed [7:0] pe11_a = hadamard_mode ? a11 : a10_to_11;
    wire signed [7:0] pe11_b = hadamard_mode ? b11 : b01_to_11;

    pe_mac u_pe00 (
        .clk       (clk),
        .rst_n     (rst_n),
        .clear_acc (clear_acc),
        .en        (en),
        .a_in      (pe00_a),
        .b_in      (pe00_b),
        .a_out     (a00_to_01),
        .b_out     (b00_to_10),
        .acc_out   (acc00)
    );

    pe_mac u_pe01 (
        .clk       (clk),
        .rst_n     (rst_n),
        .clear_acc (clear_acc),
        .en        (en),
        .a_in      (pe01_a),
        .b_in      (pe01_b),
        .a_out     (a01_unused),
        .b_out     (b01_to_11),
        .acc_out   (acc01)
    );

    pe_mac u_pe10 (
        .clk       (clk),
        .rst_n     (rst_n),
        .clear_acc (clear_acc),
        .en        (en),
        .a_in      (pe10_a),
        .b_in      (pe10_b),
        .a_out     (a10_to_11),
        .b_out     (b10_unused),
        .acc_out   (acc10)
    );

    pe_mac u_pe11 (
        .clk       (clk),
        .rst_n     (rst_n),
        .clear_acc (clear_acc),
        .en        (en),
        .a_in      (pe11_a),
        .b_in      (pe11_b),
        .a_out     (a11_unused),
        .b_out     (b11_unused),
        .acc_out   (acc11)
    );

    wire _unused = &{a01_unused, b10_unused, a11_unused, b11_unused, 1'b0};

endmodule

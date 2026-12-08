/*
 * Copyright (c) 2026 Soochow University IC Engineering Course Project
 * SPDX-License-Identifier: Apache-2.0
 *
 * Module: pe_mac (TinyNPU-Pro v2.0 — 2-Stage Pipelined Signed INT8 MAC PE)
 * Description:
 *   Stage 1: Computes 8x8 signed product and registers prod_reg + a_out/b_out.
 *   Stage 2: Accumulates sign-extended prod_reg into 20-bit signed acc_out.
 *   Pipelining splits the multiplier and 20-bit adder across 2 cycles so all
 *   9 Sky130 PVT corners (including slow 1.60V/100C) close timing cleanly @ 50 MHz.
 */

`default_nettype none

module pe_mac (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               clear_acc,
    input  wire               en,
    input  wire signed [7:0]  a_in,
    input  wire signed [7:0]  b_in,
    output reg  signed [7:0]  a_out,
    output reg  signed [7:0]  b_out,
    output reg  signed [19:0] acc_out
);

    wire signed [15:0] prod_comb;
    reg  signed [15:0] prod_reg;
    reg                prod_valid;
    wire signed [19:0] prod_ext;

    assign prod_comb = a_in * b_in;
    assign prod_ext  = {{4{prod_reg[15]}}, prod_reg};

    always @(posedge clk) begin
        if (!rst_n) begin
            a_out      <= 8'sd0;
            b_out      <= 8'sd0;
            prod_reg   <= 16'sd0;
            prod_valid <= 1'b0;
            acc_out    <= 20'sd0;
        end else if (clear_acc) begin
            a_out      <= 8'sd0;
            b_out      <= 8'sd0;
            prod_reg   <= 16'sd0;
            prod_valid <= 1'b0;
            acc_out    <= 20'sd0;
        end else begin
            // Stage 1: Multiply & forward systolic operands
            if (en) begin
                a_out      <= a_in;
                b_out      <= b_in;
                prod_reg   <= prod_comb;
                prod_valid <= 1'b1;
            end else begin
                a_out      <= 8'sd0;
                b_out      <= 8'sd0;
                prod_reg   <= 16'sd0;
                prod_valid <= 1'b0;
            end

            // Stage 2: Accumulate registered product
            if (prod_valid) begin
                acc_out <= acc_out + prod_ext;
            end
        end
    end

endmodule

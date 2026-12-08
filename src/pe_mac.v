/*
 * Copyright (c) 2026 Soochow University IC Engineering Course Project
 * SPDX-License-Identifier: Apache-2.0
 *
 * Module: pe_mac
 * Description:
 *   Output-stationary signed INT8 MAC Processing Element (PE).
 *   Computes acc <= acc + (a_in * b_in) with a 20-bit signed accumulator
 *   and registers a_in/b_in to forward east/south on the next cycle.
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

    wire signed [15:0] prod;
    wire signed [19:0] prod_ext;

    assign prod     = a_in * b_in;
    assign prod_ext = {{4{prod[15]}}, prod};

    always @(posedge clk) begin
        if (!rst_n) begin
            a_out   <= 8'sd0;
            b_out   <= 8'sd0;
            acc_out <= 20'sd0;
        end else if (clear_acc) begin
            a_out   <= 8'sd0;
            b_out   <= 8'sd0;
            acc_out <= 20'sd0;
        end else if (en) begin
            a_out   <= a_in;
            b_out   <= b_in;
            acc_out <= acc_out + prod_ext;
        end else begin
            // Clear pipeline forwarding registers between tiles while preserving accumulator
            a_out   <= 8'sd0;
            b_out   <= 8'sd0;
        end
    end

endmodule

/*
 * Copyright (c) 2026 Soochow University IC Engineering Course Project
 * SPDX-License-Identifier: Apache-2.0
 *
 * Module: post_proc
 * Description:
 *   Shared combinational post-processing datapath for INT8 inference:
 *     1) Add signed 8-bit channel bias to 20-bit signed accumulator
 *     2) Optional round-half-up + arithmetic right-shift quantization (0..7)
 *     3) Optional ReLU activation: max(0, x)
 *     4) Symmetric signed INT8 saturation clamping [-128, +127] with sat flag
 */

`default_nettype none

module post_proc (
    input  wire signed [19:0] acc_in,
    input  wire signed [7:0]  bias_in,
    input  wire        [2:0]  shift_amt,
    input  wire               round_en,
    input  wire               relu_en,
    output reg  signed [7:0]  y_out,
    output reg                sat_out
);

    wire signed [20:0] acc_ext;
    wire signed [20:0] bias_ext;
    wire signed [20:0] sum_val;
    reg  signed [20:0] round_const;
    wire signed [20:0] rounded_val;
    wire signed [20:0] shifted_val;
    wire signed [20:0] act_val;

    assign acc_ext  = {acc_in[19], acc_in};
    assign bias_ext = {{13{bias_in[7]}}, bias_in};
    assign sum_val  = acc_ext + bias_ext;

    // Rounding offset: 2^(shift_amt - 1) when round_en=1 and shift_amt>0
    always @(*) begin
        if (round_en) begin
            case (shift_amt)
                3'd1:    round_const = 21'sd1;
                3'd2:    round_const = 21'sd2;
                3'd3:    round_const = 21'sd4;
                3'd4:    round_const = 21'sd8;
                3'd5:    round_const = 21'sd16;
                3'd6:    round_const = 21'sd32;
                3'd7:    round_const = 21'sd64;
                default: round_const = 21'sd0;
            endcase
        end else begin
            round_const = 21'sd0;
        end
    end

    assign rounded_val = sum_val + round_const;
    assign shifted_val = rounded_val >>> shift_amt;
    assign act_val     = (relu_en && shifted_val[20]) ? 21'sd0 : shifted_val;

    always @(*) begin
        if (act_val > 21'sd127) begin
            y_out   = 8'sd127;
            sat_out = 1'b1;
        end else if (act_val < -21'sd128) begin
            y_out   = -8'sd128;
            sat_out = 1'b1;
        end else begin
            y_out   = act_val[7:0];
            sat_out = 1'b0;
        end
    end

endmodule

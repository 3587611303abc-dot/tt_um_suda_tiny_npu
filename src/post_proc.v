/*
 * Copyright (c) 2026 Soochow University IC Engineering Course Project
 * SPDX-License-Identifier: Apache-2.0
 *
 * Module: post_proc (TinyNPU-Pro v2.0 — Multi-Activation Quantization Pipeline)
 * Description:
 *   Shared combinational post-processing datapath:
 *     1) Optional signed 8-bit channel bias addition (21-bit internal precision)
 *     2) Optional round-half-up + arithmetic right-shift quantization (0..7)
 *     3) 4-mode neural activation function (act_mode[1:0]):
 *          2'b00: Linear (pass-through)
 *          2'b01: ReLU   : max(0, x)
 *          2'b10: Leaky-ReLU : x >= 0 ? x : (x >>> 2)  (slope = 0.25, shift-only)
 *          2'b11: ReLU6-Quant: clamp(x, 0, 64)          (bounded edge activation)
 *     4) Symmetric signed INT8 saturation clamping [-128, +127] with sat_out flag
 */

`default_nettype none

module post_proc (
    input  wire signed [19:0] acc_in,
    input  wire signed [7:0]  bias_in,
    input  wire               bias_en,
    input  wire        [2:0]  shift_amt,
    input  wire               round_en,
    input  wire        [1:0]  act_mode,
    output reg  signed [7:0]  y_out,
    output reg                sat_out
);

    wire signed [20:0] acc_ext;
    wire signed [20:0] bias_ext;
    wire signed [20:0] sum_val;
    reg  signed [20:0] round_const;
    wire signed [20:0] rounded_val;
    wire signed [20:0] shifted_val;
    reg  signed [20:0] act_val;

    assign acc_ext  = {acc_in[19], acc_in};
    assign bias_ext = bias_en ? {{13{bias_in[7]}}, bias_in} : 21'sd0;
    assign sum_val  = acc_ext + bias_ext;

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

    // 4-mode activation function
    always @(*) begin
        case (act_mode)
            2'b00: begin
                // Linear
                act_val = shifted_val;
            end
            2'b01: begin
                // ReLU
                act_val = shifted_val[20] ? 21'sd0 : shifted_val;
            end
            2'b10: begin
                // Leaky-ReLU (negative slope = 1/4)
                act_val = shifted_val[20] ? (shifted_val >>> 2) : shifted_val;
            end
            default: begin
                // Bounded ReLU6-Quant: clamp to [0, 64]
                if (shifted_val[20]) begin
                    act_val = 21'sd0;
                end else if (shifted_val > 21'sd64) begin
                    act_val = 21'sd64;
                end else begin
                    act_val = shifted_val;
                end
            end
        endcase
    end

    // Symmetric INT8 saturation clamp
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

/*
 * Copyright (c) 2026 Soochow University IC Engineering Course Project
 * SPDX-License-Identifier: Apache-2.0
 *
 * Module: pool_argmax_unit (TinyNPU-Pro v2.0)
 * Description:
 *   Combinational 2x2 spatial pooling & 4-way signed ArgMax classifier:
 *     - pool_max  : max(x0, x1, x2, x3)
 *     - pool_min  : min(x0, x1, x2, x3)
 *     - pool_avg  : arithmetic average (x0 + x1 + x2 + x3) >>> 2
 *     - pool_l1   : mean absolute feature energy (|x0|+|x1|+|x2|+|x3|) >> 2
 *     - argmax    : 2-bit index (0..3) of maximum element (ties pick lower index)
 */

`default_nettype none

module pool_argmax_unit (
    input  wire signed [7:0] x0,
    input  wire signed [7:0] x1,
    input  wire signed [7:0] x2,
    input  wire signed [7:0] x3,
    output wire signed [7:0] pool_max,
    output wire signed [7:0] pool_min,
    output wire signed [7:0] pool_avg,
    output wire        [7:0] pool_l1,
    output wire        [1:0] argmax
);

    // Pairwise max with index tracking (tie-breaker favors smaller index)
    wire signed [7:0] max_01 = (x1 > x0) ? x1 : x0;
    wire        [1:0] idx_01 = (x1 > x0) ? 2'd1 : 2'd0;

    wire signed [7:0] max_23 = (x3 > x2) ? x3 : x2;
    wire        [1:0] idx_23 = (x3 > x2) ? 2'd3 : 2'd2;

    assign pool_max = (max_23 > max_01) ? max_23 : max_01;
    assign argmax   = (max_23 > max_01) ? idx_23 : idx_01;

    // Pairwise min
    wire signed [7:0] min_01 = (x1 < x0) ? x1 : x0;
    wire signed [7:0] min_23 = (x3 < x2) ? x3 : x2;
    assign pool_min = (min_23 < min_01) ? min_23 : min_01;

    // 10-bit signed sum for exact average (x0+x1+x2+x3) >>> 2
    wire signed [9:0] sum_all = {{2{x0[7]}}, x0} + {{2{x1[7]}}, x1} +
                                {{2{x2[7]}}, x2} + {{2{x3[7]}}, x3};
    wire signed [9:0] avg_shf = sum_all >>> 2;
    assign pool_avg = avg_shf[7:0];

    // Unsigned L1 magnitude average (handles -128 -> +128 safely in 9 bits)
    wire [8:0] abs0 = x0[7] ? (~{x0[7], x0} + 9'd1) : {1'b0, x0};
    wire [8:0] abs1 = x1[7] ? (~{x1[7], x1} + 9'd1) : {1'b0, x1};
    wire [8:0] abs2 = x2[7] ? (~{x2[7], x2} + 9'd1) : {1'b0, x2};
    wire [8:0] abs3 = x3[7] ? (~{x3[7], x3} + 9'd1) : {1'b0, x3};
    wire [10:0] abs_sum = {2'b00, abs0} + {2'b00, abs1} + {2'b00, abs2} + {2'b00, abs3};
    wire [8:0]  abs_avg = abs_sum[10:2];
    assign pool_l1 = (abs_avg > 9'd255) ? 8'hFF : abs_avg[7:0];

    wire _unused = &{avg_shf[9:8], abs_sum[1:0], 1'b0};

endmodule

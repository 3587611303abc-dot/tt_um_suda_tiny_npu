/*
 * Copyright (c) 2026 Soochow University IC Engineering Course Project
 * SPDX-License-Identifier: Apache-2.0
 *
 * Module: crc8_unit (TinyNPU-Pro v2.0)
 * Description:
 *   Combinational hardware CRC-8 integrity generator (polynomial x^8 + x^2 + x + 1, 0x07)
 *   computed over the 32-bit packed output tensor {y00, y01, y10, y11} with init=0x00.
 */

`default_nettype none

module crc8_unit (
    input  wire [7:0] d0,
    input  wire [7:0] d1,
    input  wire [7:0] d2,
    input  wire [7:0] d3,
    output reg  [7:0] crc_out
);

    wire [31:0] data_in = {d0, d1, d2, d3};
    integer i;
    reg [7:0] c;

    always @(*) begin
        c = 8'h00;
        for (i = 31; i >= 0; i = i - 1) begin
            if (c[7] ^ data_in[i]) begin
                c = {c[6:0], 1'b0} ^ 8'h07;
            end else begin
                c = {c[6:0], 1'b0};
            end
        end
        crc_out = c;
    end

endmodule

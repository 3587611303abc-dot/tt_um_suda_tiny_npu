/*
 * Copyright (c) 2026 Soochow University IC Engineering Course Project
 * SPDX-License-Identifier: Apache-2.0
 *
 * Top-Level Tiny Tapeout Wrapper: tt_um_suda_tiny_npu
 * Project: TinyNPU-2x2 — 2x2 INT8 Systolic Array Edge AI Accelerator with SPI Interface
 * Target Process: SkyWater 130nm (sky130A) via Tiny Tapeout / LibreLane
 */

`default_nettype none

module tt_um_suda_tiny_npu (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered, so you can ignore it
    input  wire       clk,      // clock (50 MHz target)
    input  wire       rst_n     // reset_n - low to reset
);

    wire spi_miso;
    wire busy;
    wire done;
    wire sat_flag;
    wire irq_n;

    npu_top u_npu_top (
        .clk         (clk),
        .rst_n       (rst_n),
        .spi_sclk    (ui_in[0]),
        .spi_mosi    (ui_in[1]),
        .spi_cs_n    (ui_in[2]),
        .spi_miso    (spi_miso),
        .start_ext   (ui_in[3]),
        .relu_en_pin (ui_in[4]),
        .out_sel     (ui_in[6:5]),
        .debug_mode  (ui_in[7]),
        .data_out    (uo_out),
        .busy        (busy),
        .done        (done),
        .sat_flag    (sat_flag),
        .irq_n       (irq_n)
    );

    // Bidirectional IOs: [4:0] are dedicated outputs; [7:5] are unused inputs
    assign uio_out = {3'b000, irq_n, sat_flag, done, busy, spi_miso};
    assign uio_oe  = 8'b0001_1111;

    // Tie off unused inputs cleanly to avoid linter warnings
    wire _unused = &{ena, uio_in, 1'b0};

endmodule

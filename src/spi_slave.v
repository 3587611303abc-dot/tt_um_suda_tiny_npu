/*
 * Copyright (c) 2026 Soochow University IC Engineering Course Project
 * SPDX-License-Identifier: Apache-2.0
 *
 * Module: spi_slave
 * Description:
 *   Single-clock-domain synchronized SPI Mode 0 (CPOL=0, CPHA=0) slave.
 *   16-bit frame format (MSB first):
 *     [15]    RW   : 1 = Write, 0 = Read
 *     [14:12] RSVD : Reserved (000)
 *     [11:8]  ADDR : 4-bit register address (0x0..0xF)
 *     [7:0]   DATA : Write data on MOSI / Read data on MISO
 *
 *   All SPI inputs pass through 2-FF synchronizers to eliminate CDC issues.
 *   Recommended SCLK <= clk / 8.
 */

`default_nettype none

module spi_slave (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       spi_sclk,
    input  wire       spi_mosi,
    input  wire       spi_cs_n,
    output wire       spi_miso,
    output reg        reg_we,
    output reg  [3:0] reg_waddr,
    output reg  [7:0] reg_wdata,
    output wire [3:0] reg_raddr,
    input  wire [7:0] reg_rdata
);

    // 2-FF synchronizers + edge detection history bit
    reg [2:0] sclk_sync;
    reg [1:0] mosi_sync;
    reg [1:0] cs_n_sync;

    wire sclk_rise = (sclk_sync[2:1] == 2'b01);
    wire sclk_fall = (sclk_sync[2:1] == 2'b10);
    wire mosi_bit  = mosi_sync[1];
    wire cs_active = ~cs_n_sync[1];

    reg [3:0] bit_cnt;
    reg       cmd_rw;
    reg [3:0] addr_shift;
    reg [7:0] rx_data;
    reg [7:0] tx_shift;

    // Combinational next address available right on the 8th SCLK rising edge (bit_cnt == 7)
    wire [3:0] next_addr = {addr_shift[2:0], mosi_bit};
    assign reg_raddr     = next_addr;
    assign spi_miso      = tx_shift[7];

    always @(posedge clk) begin
        if (!rst_n) begin
            sclk_sync  <= 3'b000;
            mosi_sync  <= 2'b00;
            cs_n_sync  <= 2'b11;
            bit_cnt    <= 4'd0;
            cmd_rw     <= 1'b0;
            addr_shift <= 4'd0;
            rx_data    <= 8'd0;
            tx_shift   <= 8'd0;
            reg_we     <= 1'b0;
            reg_waddr  <= 4'd0;
            reg_wdata  <= 8'd0;
        end else begin
            // Synchronize external SPI signals into system clock domain
            sclk_sync <= {sclk_sync[1:0], spi_sclk};
            mosi_sync <= {mosi_sync[0], spi_mosi};
            cs_n_sync <= {cs_n_sync[0], spi_cs_n};

            // Default: single-cycle write-enable pulse
            reg_we <= 1'b0;

            if (!cs_active) begin
                bit_cnt    <= 4'd0;
                cmd_rw     <= 1'b0;
                addr_shift <= 4'd0;
                rx_data    <= 8'd0;
                tx_shift   <= 8'd0;
            end else begin
                if (sclk_rise) begin
                    case (bit_cnt)
                        4'd0: begin
                            cmd_rw  <= mosi_bit;
                            bit_cnt <= 4'd1;
                        end
                        4'd1, 4'd2, 4'd3: begin
                            // Reserved header bits
                            bit_cnt <= bit_cnt + 4'd1;
                        end
                        4'd4, 4'd5, 4'd6: begin
                            addr_shift <= {addr_shift[2:0], mosi_bit};
                            bit_cnt    <= bit_cnt + 4'd1;
                        end
                        4'd7: begin
                            addr_shift <= next_addr;
                            if (!cmd_rw) begin
                                // Load read data immediately; MSB is ready before 9th SCLK rise
                                tx_shift <= reg_rdata;
                            end else begin
                                tx_shift <= 8'd0;
                            end
                            bit_cnt <= 4'd8;
                        end
                        4'd8, 4'd9, 4'd10, 4'd11, 4'd12, 4'd13, 4'd14: begin
                            rx_data <= {rx_data[6:0], mosi_bit};
                            bit_cnt <= bit_cnt + 4'd1;
                        end
                        4'd15: begin
                            if (cmd_rw) begin
                                reg_we    <= 1'b1;
                                reg_waddr <= addr_shift;
                                reg_wdata <= {rx_data[6:0], mosi_bit};
                            end
                            bit_cnt <= 4'd0;
                        end
                        default: begin
                            bit_cnt <= 4'd0;
                        end
                    endcase
                end else if (sclk_fall) begin
                    // Shift out next TX bit on falling edges 9..15 (bit_cnt == 9..15)
                    if (!cmd_rw && (bit_cnt >= 4'd9)) begin
                        tx_shift <= {tx_shift[6:0], 1'b0};
                    end
                end
            end
        end
    end

endmodule

/*
 * Tiny Tapeout Top Wrapper for APB4-UART + SPI-to-APB4 Bridge
 * SPDX-License-Identifier: Apache-2.0
 */

`timescale 1ns / 1ps
`default_nettype none

module tt_um_trankien2408_apb_uart (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path (unused)
    output wire [7:0] uio_out,  // IOs: Output path (unused -> 0)
    output wire [7:0] uio_oe,   // IOs: Enable path (all input -> 0)
    input  wire       ena,      // always 1 when the design is powered
    input  wire       clk,      // clock (25 MHz nominal)
    input  wire       rst_n     // reset_n - low to reset
);

    top_spi2apb_uart u_top_spi2apb_uart (
        .ui_in   (ui_in),
        .uo_out  (uo_out),
        .uio_in  (uio_in),
        .uio_out (uio_out),
        .uio_oe  (uio_oe),
        .ena     (ena),
        .clk     (clk),
        .rst_n   (rst_n)
    );

endmodule

`default_nettype wire

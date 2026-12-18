`timescale 1ns/1ps

// =============================================================================
// Module: top_spi2apb_uart
// Description:
//   Tiny Tapeout top-level wrapper integrating spi2apb bridge and apb_uart core.
//
// Pin Mapping (per APB-UART Spec Section 2):
//   ui_in[0]   : rx
//   ui_in[1]   : cts_n
//   ui_in[2]   : spi_cs_n
//   ui_in[3]   : spi_sclk
//   ui_in[4]   : spi_mosi
//   ui_in[7:5] : scan_en, scan_in, test_mode (reserved/unused)
//
//   uo_out[0]  : tx
//   uo_out[1]  : rts_n
//   uo_out[2]  : spi_miso
//   uo_out[3]  : tx_done
//   uo_out[4]  : rx_done
//   uo_out[5]  : parity_err
//   uo_out[6]  : irq
//   uo_out[7]  : 1'b0 (scan_out reserved)
//
//   uio_out    : 8'h00 (unused)
//   uio_oe     : 8'h00 (all inputs)
// =============================================================================

module top_spi2apb_uart (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path (unused)
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (0=input, 1=output)
    input  wire       ena,      // Design enable
    input  wire       clk,      // System clock (pclk, 25 MHz)
    input  wire       rst_n     // Active-low async reset (presetn)
);

    assign uio_out = 8'h00;
    assign uio_oe  = 8'h00;

    // Suppress unused-input lint warnings cleanly without leaving dangling nets
    wire unused_ok = &{1'b0, ena, uio_in, ui_in[7:5]};

    // Dedicated input mapping
    wire rx       = ui_in[0];
    wire cts_n    = ui_in[1];
    wire spi_cs_n = ui_in[2];
    wire spi_sclk = ui_in[3];
    wire spi_mosi = ui_in[4];

    // Internal APB4 bus connecting spi2apb to apb_uart
    wire        psel;
    wire        penable;
    wire        pwrite;
    wire [11:0] paddr;
    wire [3:0]  pstrb;
    wire [31:0] pwdata;
    wire        pready;
    wire        pslverr;
    wire [31:0] prdata;

    // 2-FF Reset Synchronizer (async assert, sync deassert in clk domain)
    reg [1:0] rst_sync;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            rst_sync <= 2'b00;
        else
            rst_sync <= {rst_sync[0], 1'b1};
    end
    wire presetn_sync = rst_sync[1];

    // Core status & UART outputs
    wire tx;
    wire rts_n;
    wire spi_miso;
    wire tx_done;
    wire rx_done;
    wire parity_err;
    wire irq;

    spi2apb u_spi2apb (
        .pclk     (clk),
        .presetn  (presetn_sync),
        .spi_cs_n (spi_cs_n),
        .spi_sclk (spi_sclk),
        .spi_mosi (spi_mosi),
        .spi_miso (spi_miso),
        .psel     (psel),
        .penable  (penable),
        .pwrite   (pwrite),
        .paddr    (paddr),
        .pstrb    (pstrb),
        .pwdata   (pwdata),
        .pready   (pready),
        .pslverr  (pslverr),
        .prdata   (prdata)
    );

    apb_uart u_apb_uart (
        .pclk       (clk),
        .presetn    (presetn_sync),
        .psel       (psel),
        .penable    (penable),
        .pwrite     (pwrite),
        .paddr      (paddr),
        .pstrb      (pstrb),
        .pwdata     (pwdata),
        .pready     (pready),
        .pslverr    (pslverr),
        .prdata     (prdata),
        .rx         (rx),
        .cts_n      (cts_n),
        .tx         (tx),
        .rts_n      (rts_n),
        .irq        (irq),
        .tx_done    (tx_done),
        .rx_done    (rx_done),
        .parity_err (parity_err)
    );

    // Dedicated output mapping
    assign uo_out = {
        unused_ok & 1'b0, // uo_out[7]: scan_out tied 0
        irq,              // uo_out[6]
        parity_err,       // uo_out[5]
        rx_done,          // uo_out[4]
        tx_done,          // uo_out[3]
        spi_miso,         // uo_out[2]
        rts_n,            // uo_out[1]
        tx                // uo_out[0]
    };

endmodule

`timescale 1ns/1ps

module apb_uart (
    input  wire        pclk,
    input  wire        presetn,
    input  wire        psel,
    input  wire        penable,
    input  wire        pwrite,
    input  wire [11:0] paddr,
    input  wire [3:0]  pstrb,
    input  wire [31:0] pwdata,
    output wire        pready,
    output wire        pslverr,
    output wire [31:0] prdata,
    input  wire        rx,
    input  wire        cts_n,
    output wire        tx,
    output wire        rts_n,
    output reg         irq,
    output wire        tx_done,
    output wire        rx_done,
    output wire        parity_err
);

    // Register storage
    reg [7:0]  tx_data;
    reg [1:0]  cfg_data_bits;
    reg        cfg_stop_bits;
    reg        cfg_parity_en;
    reg        cfg_parity_type;
    reg        cfg_tx_dis;
    reg        cfg_rx_dis;
    reg [11:0] baud_div_int;
    reg [3:0]  baud_div_frac;
    reg        ier_tx_done;
    reg        ier_rx_done;
    reg        ier_err;

    // Status & UART internal signals
    wire [7:0] rx_data;
    wire       rx_busy;
    wire       frame_err;
    wire       overrun;
    wire       tick;

    // Soft reset state tracking
    reg [1:0] soft_rst_cnt;
    wire soft_rst_active = (soft_rst_cnt != 2'd0);

    // APB handshake & error checking
    wire apb_access = psel && penable;
    wire [11:0] next_div_int = {
        (pstrb[1] ? pwdata[11:8] : baud_div_int[11:8]),
        (pstrb[0] ? pwdata[7:0]  : baud_div_int[7:0])
    };

    reg pslverr_comb;
    reg [31:0] prdata_comb;

    always @* begin
        pslverr_comb = 1'b0;
        prdata_comb  = 32'd0;

        if (psel && penable) begin
            // E1: Unmapped address or unaligned address
            if ((paddr[1:0] != 2'b00) ||
                !(paddr == 12'h000 || paddr == 12'h004 || paddr == 12'h008 ||
                  paddr == 12'h00C || paddr == 12'h010 || paddr == 12'h014 ||
                  paddr == 12'h018)) begin
                pslverr_comb = 1'b1;
                prdata_comb  = 32'd0;
            end else if (pwrite) begin
                // E2: Write to RO register (RXDATA or STAT)
                if (paddr == 12'h004 || paddr == 12'h010) begin
                    pslverr_comb = 1'b1;
                end
                // Soft reset write: Never an error!
                else if (paddr == 12'h00C && pstrb[1] && pwdata[8]) begin
                    pslverr_comb = 1'b0;
                end
                // E3: Write TXDATA (pstrb[0]) or start_tx (pstrb[0] & pwdata[0]) when tx_done == 0
                else if (!tx_done && ((paddr == 12'h000 && pstrb[0]) ||
                                      (paddr == 12'h00C && pstrb[0] && pwdata[0]))) begin
                    pslverr_comb = 1'b1;
                end
                // E4: Write CFG (pstrb[0]) or BAUD (pstrb[0]|pstrb[1]) when tx_done == 0 or rx_busy == 1
                else if ((!tx_done || rx_busy) &&
                         ((paddr == 12'h008 && pstrb[0]) ||
                          (paddr == 12'h014 && (pstrb[0] || pstrb[1])))) begin
                    pslverr_comb = 1'b1;
                end
                // E5: Write BAUD resulting in div_int == 0
                else if (paddr == 12'h014 && (pstrb[0] || pstrb[1])) begin
                    if (next_div_int == 12'd0) begin
                        pslverr_comb = 1'b1;
                    end
                end
            end else begin
                // Read: valid addresses
                case (paddr)
                    12'h000: prdata_comb = {24'd0, tx_data};
                    12'h004: prdata_comb = {24'd0, rx_data};
                    12'h008: prdata_comb = {25'd0, cfg_rx_dis, cfg_tx_dis, cfg_parity_type, cfg_parity_en, cfg_stop_bits, cfg_data_bits};
                    12'h00C: prdata_comb = 32'd0;
                    12'h010: prdata_comb = {24'd0, overrun, frame_err, cfg_rx_dis, cfg_tx_dis, rx_busy, parity_err, rx_done, tx_done};
                    12'h014: prdata_comb = {16'd0, baud_div_frac, baud_div_int};
                    12'h018: prdata_comb = {29'd0, ier_err, ier_rx_done, ier_tx_done};
                    default: prdata_comb = 32'd0;
                endcase
            end
        end
    end

    assign pready  = 1'b1;
    assign pslverr = pslverr_comb;
    assign prdata  = pslverr_comb ? 32'd0 : prdata_comb;

    wire apb_write_commit = apb_access && pwrite && !pslverr_comb;
    wire apb_read_commit  = apb_access && !pwrite && !pslverr_comb;

    // Detect soft reset write (CTRL[8])
    wire is_soft_rst_write = apb_write_commit && (paddr == 12'h00C) && pstrb[1] && pwdata[8];

    // Detect start tx write (CTRL[0]) - suppressed if soft reset is commanded simultaneously
    wire is_start_tx = apb_write_commit && (paddr == 12'h00C) && pstrb[0] && pwdata[0] && !(pstrb[1] && pwdata[8]);

    // Read clear for RXDATA
    wire rx_read_clr = apb_read_commit && (paddr == 12'h004);

    // Soft reset counter logic
    always @(posedge pclk or negedge presetn) begin
        if (!presetn) begin
            soft_rst_cnt <= 2'd0;
        end else begin
            if (is_soft_rst_write) begin
                soft_rst_cnt <= 2'd2;
            end else if (soft_rst_cnt != 2'd0) begin
                soft_rst_cnt <= soft_rst_cnt - 1'b1;
            end
        end
    end

    // Register Write & Reset logic
    always @(posedge pclk or negedge presetn) begin
        if (!presetn) begin
            tx_data         <= 8'd0;
            cfg_data_bits   <= 2'd0;
            cfg_stop_bits   <= 1'b0;
            cfg_parity_en   <= 1'b0;
            cfg_parity_type <= 1'b0;
            cfg_tx_dis      <= 1'b0;
            cfg_rx_dis      <= 1'b0;
            baud_div_int    <= 12'h00D;
            baud_div_frac   <= 4'h9;
            ier_tx_done     <= 1'b0;
            ier_rx_done     <= 1'b0;
            ier_err         <= 1'b0;
        end else if (soft_rst_active) begin
            tx_data         <= 8'd0;
            cfg_data_bits   <= 2'd0;
            cfg_stop_bits   <= 1'b0;
            cfg_parity_en   <= 1'b0;
            cfg_parity_type <= 1'b0;
            cfg_tx_dis      <= 1'b0;
            cfg_rx_dis      <= 1'b0;
            baud_div_int    <= 12'h00D;
            baud_div_frac   <= 4'h9;
            ier_tx_done     <= 1'b0;
            ier_rx_done     <= 1'b0;
            ier_err         <= 1'b0;
        end else if (apb_write_commit) begin
            case (paddr)
                12'h000: begin
                    if (pstrb[0]) tx_data <= pwdata[7:0];
                end
                12'h008: begin
                    if (pstrb[0]) begin
                        cfg_data_bits   <= pwdata[1:0];
                        cfg_stop_bits   <= pwdata[2];
                        cfg_parity_en   <= pwdata[3];
                        cfg_parity_type <= pwdata[4];
                        cfg_tx_dis      <= pwdata[5];
                        cfg_rx_dis      <= pwdata[6];
                    end
                end
                12'h014: begin
                    if (pstrb[0]) baud_div_int[7:0]  <= pwdata[7:0];
                    if (pstrb[1]) begin
                        baud_div_int[11:8] <= pwdata[11:8];
                        baud_div_frac      <= pwdata[15:12];
                    end
                end
                12'h018: begin
                    if (pstrb[0]) begin
                        ier_tx_done <= pwdata[0];
                        ier_rx_done <= pwdata[1];
                        ier_err     <= pwdata[2];
                    end
                end
                default: begin end
            endcase
        end
    end

    // Level Interrupt IRQ generation
    wire irq_comb = (ier_tx_done & tx_done)
                  | (ier_rx_done & rx_done)
                  | (ier_err & (parity_err | frame_err | overrun));

    always @(posedge pclk or negedge presetn) begin
        if (!presetn) begin
            irq <= 1'b0;
        end else if (soft_rst_active) begin
            irq <= 1'b0;
        end else begin
            irq <= irq_comb;
        end
    end

    // Submodule Instantiations
    baud_rate_gen u_baud (
        .pclk(pclk),
        .presetn(presetn),
        .soft_rst(soft_rst_active),
        .div_int(baud_div_int),
        .div_frac(baud_div_frac),
        .tick(tick)
    );

    uart_tx u_tx (
        .pclk(pclk),
        .presetn(presetn),
        .soft_rst(soft_rst_active),
        .tick(tick),
        .cts_n(cts_n),
        .tx_data(tx_data),
        .data_bits(cfg_data_bits),
        .stop_bits(cfg_stop_bits),
        .parity_en(cfg_parity_en),
        .parity_type(cfg_parity_type),
        .tx_dis(cfg_tx_dis),
        .start_tx(is_start_tx),
        .tx(tx),
        .tx_done(tx_done)
    );

    uart_rx u_rx (
        .pclk(pclk),
        .presetn(presetn),
        .soft_rst(soft_rst_active),
        .tick(tick),
        .rx(rx),
        .data_bits(cfg_data_bits),
        .stop_bits(cfg_stop_bits),
        .parity_en(cfg_parity_en),
        .parity_type(cfg_parity_type),
        .rx_dis(cfg_rx_dis),
        .rx_read_clr(rx_read_clr),
        .rx_data(rx_data),
        .rx_done(rx_done),
        .rx_busy(rx_busy),
        .parity_err(parity_err),
        .frame_err(frame_err),
        .overrun(overrun),
        .rts_n(rts_n)
    );

endmodule

`timescale 1ns/1ps

// =============================================================================
// Module: spi2apb
// Description:
//   SPI Slave (Mode 0: CPOL=0, CPHA=0, MSB-first, 56-bit / 7-byte fixed frame)
//   to AMBA APB4 Master bridge for apb_uart Tiny Tapeout wrapper.
//
// Frame format (56 bits, MSB first, f_SCLK <= f_pclk / 10):
//   B0    (bits  0.. 7): MOSI = {rw, 3'b000, paddr[5:2]} | MISO = 0x00
//   B1    (bits  8..15): MOSI = 0x00 (turnaround)        | MISO = 0x00
//   B2-B5 (bits 16..47): MOSI = pwdata[31:0] (if rw=1)   | MISO = prdata[31:0] (if rw=0)
//   B6    (bits 48..55): MOSI = 0x00                     | MISO = {6'b0, cmd_err, pslverr}
//
// Timing & Rules (per APB-UART Spec Section 9):
//   - spi_cs_n, spi_sclk, spi_mosi pass through 2-FF synchronizers in pclk domain.
//     spi_sclk is NEVER used as a clock.
//   - READ  (rw=0): APB transaction starts immediately after 8th SCLK rising edge
//     (end of B0); prdata and pslverr are latched in B1 before bit 16.
//   - WRITE (rw=1): APB transaction starts immediately after 48th SCLK rising edge
//     (end of B5); pslverr is latched before bit 55 (B6[0]).
//   - cmd[6:4] != 3'b000: no APB transaction, B6 reports cmd_err = 1.
//   - cmd[3:0] > 6 (with cmd[6:4]==000): APB transaction runs, apb_uart returns pslverr = 1 (E1).
//   - spi_cs_n = 1 before bit 56: aborts frame, forces spi_miso = 0; an already-started
//     APB transaction finishes cleanly without violating APB4 protocol.
// =============================================================================

module spi2apb (
    input  wire        pclk,
    input  wire        presetn,

    // SPI Slave interface (asynchronous to pclk)
    input  wire        spi_cs_n,
    input  wire        spi_sclk,
    input  wire        spi_mosi,
    output wire        spi_miso,

    // APB4 Master interface (synchronous to pclk)
    output reg         psel,
    output reg         penable,
    output reg         pwrite,
    output reg  [11:0] paddr,
    output reg  [3:0]  pstrb,
    output reg  [31:0] pwdata,
    input  wire        pready,
    input  wire        pslverr,
    input  wire [31:0] prdata
);

    // -------------------------------------------------------------------------
    // 1. 2-FF Synchronizers & Edge Detectors (pclk domain)
    // -------------------------------------------------------------------------
    reg [1:0] cs_n_sync;
    reg [2:0] sclk_sync;
    reg [1:0] mosi_sync;

    always @(posedge pclk or negedge presetn) begin
        if (!presetn) begin
            cs_n_sync <= 2'b11;
            sclk_sync <= 3'b000;
            mosi_sync <= 2'b00;
        end else begin
            cs_n_sync <= {cs_n_sync[0], spi_cs_n};
            sclk_sync <= {sclk_sync[1:0], spi_sclk};
            mosi_sync <= {mosi_sync[0], spi_mosi};
        end
    end

    wire cs_active = ~cs_n_sync[1];
    wire sclk_rise = (sclk_sync[2:1] == 2'b01);
    wire sclk_fall = (sclk_sync[2:1] == 2'b10);
    wire mosi_bit  = mosi_sync[1];

    // -------------------------------------------------------------------------
    // 2. SPI Frame Control & APB4 Master FSM
    // -------------------------------------------------------------------------
    localparam APB_IDLE   = 2'd0;
    localparam APB_SETUP  = 2'd1;
    localparam APB_ACCESS = 2'd2;

    reg [1:0]  apb_state;
    reg [5:0]  bit_cnt;       // 0..55 (saturates at 56)
    reg [7:0]  cmd_reg;       // Captured B0 command byte
    reg [31:0] wdata_shift;   // Captured B2..B5 MOSI data
    reg [31:0] rdata_shift;   // Snapshot PRDATA shifted MSB-first on MISO during B2..B5
    reg        cmd_err;       // 1 when cmd[6:4] != 3'b000
    reg        apb_err;       // Latched APB pslverr for B6[0]
    reg        miso_reg;      // Registered MISO output bit

    wire [7:0]  cmd_full   = {cmd_reg[6:0], mosi_bit};
    wire [31:0] wdata_full = {wdata_shift[30:0], mosi_bit};

    wire apb_start_rd = cs_active && sclk_rise && (bit_cnt == 6'd7)  &&
                        (cmd_full[6:4] == 3'b000) && (cmd_full[7] == 1'b0);
    wire apb_start_wr = cs_active && sclk_rise && (bit_cnt == 6'd47) &&
                        !cmd_err && (cmd_reg[7] == 1'b1);
    wire apb_rd_done  = (apb_state == APB_ACCESS) && pready && !pwrite && cs_active;

    // APB4 Master FSM: decoupled from CS abort once initiated
    always @(posedge pclk or negedge presetn) begin
        if (!presetn) begin
            apb_state <= APB_IDLE;
            psel      <= 1'b0;
            penable   <= 1'b0;
            pwrite    <= 1'b0;
            paddr     <= 12'd0;
            pstrb     <= 4'd0;
            pwdata    <= 32'd0;
            apb_err   <= 1'b0;
        end else begin
            if (!cs_active && (apb_state == APB_IDLE)) begin
                apb_err <= 1'b0;
            end

            case (apb_state)
                APB_IDLE: begin
                    psel    <= 1'b0;
                    penable <= 1'b0;
                    if (apb_start_rd) begin
                        apb_state <= APB_SETUP;
                        psel      <= 1'b1;
                        penable   <= 1'b0;
                        pwrite    <= 1'b0;
                        paddr     <= {6'd0, cmd_full[3:0], 2'b00};
                        pstrb     <= 4'b0000;
                        pwdata    <= 32'd0;
                    end else if (apb_start_wr) begin
                        apb_state <= APB_SETUP;
                        psel      <= 1'b1;
                        penable   <= 1'b0;
                        pwrite    <= 1'b1;
                        paddr     <= {6'd0, cmd_reg[3:0], 2'b00};
                        pstrb     <= 4'b1111;
                        pwdata    <= wdata_full;
                    end
                end

                APB_SETUP: begin
                    psel      <= 1'b1;
                    penable   <= 1'b1;
                    apb_state <= APB_ACCESS;
                end

                APB_ACCESS: begin
                    if (pready) begin
                        psel      <= 1'b0;
                        penable   <= 1'b0;
                        apb_state <= APB_IDLE;
                        if (cs_active) begin
                            apb_err <= pslverr;
                        end
                    end
                end

                default: begin
                    apb_state <= APB_IDLE;
                    psel      <= 1'b0;
                    penable   <= 1'b0;
                end
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // 3. SPI Shift Logic (Sample MOSI on sclk_rise, Drive MISO on sclk_fall)
    // -------------------------------------------------------------------------
    always @(posedge pclk or negedge presetn) begin
        if (!presetn) begin
            bit_cnt     <= 6'd0;
            cmd_reg     <= 8'd0;
            wdata_shift <= 32'd0;
            rdata_shift <= 32'd0;
            cmd_err     <= 1'b0;
            miso_reg    <= 1'b0;
        end else if (!cs_active) begin
            bit_cnt     <= 6'd0;
            cmd_reg     <= 8'd0;
            wdata_shift <= 32'd0;
            rdata_shift <= 32'd0;
            cmd_err     <= 1'b0;
            miso_reg    <= 1'b0;
        end else begin
            // Capture APB read snapshot during B1 turnaround
            if (apb_rd_done) begin
                rdata_shift <= prdata;
            end

            // Mode 0: Sample MOSI on SCLK rising edge
            if (sclk_rise) begin
                if (bit_cnt < 6'd8) begin
                    cmd_reg <= cmd_full;
                    if (bit_cnt == 6'd7) begin
                        cmd_err <= (cmd_full[6:4] != 3'b000);
                    end
                end else if ((bit_cnt >= 6'd16) && (bit_cnt < 6'd48)) begin
                    wdata_shift <= wdata_full;
                end

                if (bit_cnt < 6'd56) begin
                    bit_cnt <= bit_cnt + 6'd1;
                end
            end

            // Mode 0: Update MISO on SCLK falling edge for the upcoming bit
            if (sclk_fall) begin
                if ((bit_cnt >= 6'd16) && (bit_cnt < 6'd48)) begin
                    if (!cmd_reg[7] && !cmd_err) begin
                        miso_reg    <= rdata_shift[31];
                        rdata_shift <= {rdata_shift[30:0], 1'b0};
                    end else begin
                        miso_reg <= 1'b0;
                    end
                end else if (bit_cnt == 6'd54) begin
                    miso_reg <= cmd_err;
                end else if (bit_cnt == 6'd55) begin
                    miso_reg <= apb_err;
                end else begin
                    miso_reg <= 1'b0;
                end
            end
        end
    end

    // MISO must stay 0 when CS is deselected
    assign spi_miso = cs_active ? miso_reg : 1'b0;

endmodule

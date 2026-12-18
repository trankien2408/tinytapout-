`timescale 1ns/1ps

// =============================================================================
// Module: spi2apb (Area-Optimized C2 Variant)
// Description:
//   SPI Slave (Mode 0, CPOL=0, CPHA=0) to AMBA APB4 Master Bridge.
//   Shares a single 16-bit shift register (data_shift) between SPI write
//   capture (B4..B5) and SPI read output (B4..B5), and drives APB4 paddr/
//   pwrite/pstrb/pwdata combinationally from latched cmd_reg & data_shift.
//   100% protocol-compatible with apb_uart Spec 1.2 (16-bit max register data).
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
    output wire        pwrite,
    output wire [11:0] paddr,
    output wire [3:0]  pstrb,
    output wire [31:0] pwdata,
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
    reg [15:0] data_shift;    // Shared WDATA(in)/RDATA(out) 16-bit shift register
    reg        cmd_err;       // 1 when cmd[6:4] != 3'b000
    reg        apb_err;       // Latched APB pslverr for B6[0]
    reg        miso_reg;      // Registered MISO output bit

    wire [7:0] cmd_full = {cmd_reg[6:0], mosi_bit};

    wire apb_start_rd = cs_active && sclk_rise && (bit_cnt == 6'd7)  &&
                        (cmd_full[6:4] == 3'b000) && (cmd_full[7] == 1'b0);
    wire apb_start_wr = cs_active && sclk_rise && (bit_cnt == 6'd47) &&
                        !cmd_err && (cmd_reg[7] == 1'b1);
    wire apb_rd_done  = (apb_state == APB_ACCESS) && pready && !cmd_reg[7] && cs_active;

    // Combinational APB outputs driven from stable latched cmd_reg & data_shift
    assign pwrite = psel ? cmd_reg[7] : 1'b0;
    assign paddr  = psel ? {6'd0, cmd_reg[3:0], 2'b00} : 12'd0;
    assign pstrb  = (psel && cmd_reg[7]) ? 4'b1111 : 4'b0000;
    assign pwdata = (psel && cmd_reg[7]) ? {16'd0, data_shift} : 32'd0;

    // APB4 Master FSM: decoupled from CS abort once initiated
    always @(posedge pclk or negedge presetn) begin
        if (!presetn) begin
            apb_state <= APB_IDLE;
            psel      <= 1'b0;
            penable   <= 1'b0;
            apb_err   <= 1'b0;
        end else begin
            if (!cs_active && (apb_state == APB_IDLE)) begin
                apb_err <= 1'b0;
            end

            case (apb_state)
                APB_IDLE: begin
                    psel    <= 1'b0;
                    penable <= 1'b0;
                    if (apb_start_rd || apb_start_wr) begin
                        apb_state <= APB_SETUP;
                        psel      <= 1'b1;
                        penable   <= 1'b0;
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
            bit_cnt    <= 6'd0;
            cmd_reg    <= 8'd0;
            data_shift <= 16'd0;
            cmd_err    <= 1'b0;
            miso_reg   <= 1'b0;
        end else if (!cs_active) begin
            bit_cnt    <= 6'd0;
            cmd_reg    <= 8'd0;
            data_shift <= 16'd0;
            cmd_err    <= 1'b0;
            miso_reg   <= 1'b0;
        end else begin
            // Capture APB read snapshot during B1 turnaround
            if (apb_rd_done) begin
                data_shift <= prdata[15:0];
            end

            // Mode 0: Sample MOSI on SCLK rising edge
            if (sclk_rise) begin
                if (bit_cnt < 6'd8) begin
                    cmd_reg <= cmd_full;
                    if (bit_cnt == 6'd7) begin
                        cmd_err <= (cmd_full[6:4] != 3'b000);
                    end
                end else if ((bit_cnt >= 6'd32) && (bit_cnt < 6'd48) && cmd_reg[7]) begin
                    data_shift <= {data_shift[14:0], mosi_bit};
                end

                if (bit_cnt < 6'd56) begin
                    bit_cnt <= bit_cnt + 6'd1;
                end
            end

            // Mode 0: Update MISO on SCLK falling edge for the upcoming bit
            if (sclk_fall) begin
                if ((bit_cnt >= 6'd32) && (bit_cnt < 6'd48) && !cmd_reg[7] && !cmd_err) begin
                    miso_reg   <= data_shift[15];
                    data_shift <= {data_shift[14:0], 1'b0};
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

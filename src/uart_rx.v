`timescale 1ns/1ps

module uart_rx (
    input  wire        pclk,
    input  wire        presetn,
    input  wire        soft_rst,
    input  wire        tick,
    input  wire        rx,
    input  wire [1:0]  data_bits,
    input  wire        stop_bits,
    input  wire        parity_en,
    input  wire        parity_type,
    input  wire        rx_dis,
    input  wire        rx_read_clr,
    output reg  [7:0]  rx_data,
    output reg         rx_done,
    output reg         rx_busy,
    output reg         parity_err,
    output reg         frame_err,
    output reg         overrun,
    output wire        rts_n
);

    localparam IDLE   = 3'd0;
    localparam START  = 3'd1;
    localparam DATA   = 3'd2;
    localparam PARITY = 3'd3;
    localparam STOP1  = 3'd4;
    localparam STOP2  = 3'd5;

    reg [2:0] state;
    reg [3:0] tick_cnt;
    reg [2:0] bit_idx;
    reg [7:0] shreg;
    reg       par_calc;
    reg       par_err_detected;
    reg       frame_err_detected;
    reg       rx_idle_seen;
    reg       rst_hold;

    // 2-FF Synchronizer for rx
    reg rx_meta, rx_sync;
    always @(posedge pclk or negedge presetn) begin
        if (!presetn) begin
            rx_meta  <= 1'b1;
            rx_sync  <= 1'b1;
            rst_hold <= 1'b1;
        end else begin
            rx_meta  <= rx;
            rx_sync  <= rx_meta;
            rst_hold <= 1'b0;
        end
    end

    wire [2:0] max_bits = (data_bits == 2'b00) ? 3'd4 :
                          (data_bits == 2'b01) ? 3'd5 :
                          (data_bits == 2'b10) ? 3'd6 : 3'd7;

    wire [7:0] masked_rx = (data_bits == 2'b00) ? {3'b0, shreg[4:0]} :
                           (data_bits == 2'b01) ? {2'b0, shreg[5:0]} :
                           (data_bits == 2'b10) ? {1'b0, shreg[6:0]} : shreg[7:0];

    assign rts_n = !presetn || rst_hold || soft_rst || rx_dis || rx_done;

    always @(posedge pclk or negedge presetn) begin
        if (!presetn) begin
            state              <= IDLE;
            tick_cnt           <= 4'd0;
            bit_idx            <= 3'd0;
            shreg              <= 8'd0;
            par_calc           <= 1'b0;
            par_err_detected   <= 1'b0;
            frame_err_detected <= 1'b0;
            rx_idle_seen       <= 1'b1;
            rx_busy            <= 1'b0;
            rx_done            <= 1'b0;
            rx_data            <= 8'd0;
            parity_err         <= 1'b0;
            frame_err          <= 1'b0;
            overrun            <= 1'b0;
        end else if (soft_rst) begin
            state              <= IDLE;
            tick_cnt           <= 4'd0;
            bit_idx            <= 3'd0;
            shreg              <= 8'd0;
            par_calc           <= 1'b0;
            par_err_detected   <= 1'b0;
            frame_err_detected <= 1'b0;
            rx_idle_seen       <= 1'b0;
            rx_busy            <= 1'b0;
            rx_done            <= 1'b0;
            rx_data            <= 8'd0;
            parity_err         <= 1'b0;
            frame_err          <= 1'b0;
            overrun            <= 1'b0;
        end else begin
            // Handling APB read-clear
            if (rx_read_clr) begin
                rx_done    <= 1'b0;
                parity_err <= 1'b0;
                frame_err  <= 1'b0;
                overrun    <= 1'b0;
            end

            case (state)
                IDLE: begin
                    rx_busy <= 1'b0;
                    if (rx_sync) begin
                        rx_idle_seen <= 1'b1;
                    end
                    if (tick && rx_idle_seen && !rx_sync && !rx_dis) begin
                        state              <= START;
                        tick_cnt           <= 4'd1;
                        rx_busy            <= 1'b0;
                        rx_idle_seen       <= 1'b0;
                        par_err_detected   <= 1'b0;
                        frame_err_detected <= 1'b0;
                    end
                end

                START: begin
                    if (tick) begin
                        if (tick_cnt == 4'd7) begin
                            // Sample at mid-start bit to verify valid start
                            if (rx_sync == 1'b1) begin
                                // False start glitch: abort to IDLE
                                state        <= IDLE;
                                rx_busy      <= 1'b0;
                                rx_idle_seen <= 1'b1;
                            end else begin
                                rx_busy  <= 1'b1;
                                tick_cnt <= tick_cnt + 1'b1;
                            end
                        end else if (tick_cnt == 4'd15) begin
                            tick_cnt <= 4'd0;
                            bit_idx  <= 3'd0;
                            shreg    <= 8'd0;
                            par_calc <= 1'b0;
                            state    <= DATA;
                        end else begin
                            tick_cnt <= tick_cnt + 1'b1;
                        end
                    end
                end

                DATA: begin
                    rx_busy <= 1'b1;
                    if (tick) begin
                        if (tick_cnt == 4'd7) begin
                            // Sample data bit
                            shreg[bit_idx] <= rx_sync;
                            par_calc       <= par_calc ^ rx_sync;
                            tick_cnt       <= tick_cnt + 1'b1;
                        end else if (tick_cnt == 4'd15) begin
                            tick_cnt <= 4'd0;
                            if (bit_idx == max_bits) begin
                                if (parity_en) begin
                                    state <= PARITY;
                                end else begin
                                    state <= STOP1;
                                end
                            end else begin
                                bit_idx <= bit_idx + 1'b1;
                            end
                        end else begin
                            tick_cnt <= tick_cnt + 1'b1;
                        end
                    end
                end

                PARITY: begin
                    rx_busy <= 1'b1;
                    if (tick) begin
                        if (tick_cnt == 4'd7) begin
                            // Sample parity bit
                            if (rx_sync != ((parity_type == 1'b1) ? par_calc : ~par_calc)) begin
                                par_err_detected <= 1'b1;
                            end
                            tick_cnt <= tick_cnt + 1'b1;
                        end else if (tick_cnt == 4'd15) begin
                            tick_cnt <= 4'd0;
                            state    <= STOP1;
                        end else begin
                            tick_cnt <= tick_cnt + 1'b1;
                        end
                    end
                end

                STOP1: begin
                    rx_busy <= 1'b1;
                    if (tick) begin
                        if (tick_cnt == 4'd7) begin
                            // Sample stop bit 1
                            if (rx_sync == 1'b0) begin
                                frame_err_detected <= 1'b1;
                            end

                            if (!stop_bits) begin
                                // 1 stop bit: return to IDLE immediately at mid-stop
                                state        <= IDLE;
                                rx_busy      <= 1'b0;
                                rx_idle_seen <= rx_sync;
                                if (rx_done && !rx_read_clr) begin
                                    overrun <= 1'b1;
                                end else begin
                                    rx_data    <= masked_rx;
                                    rx_done    <= 1'b1;
                                    parity_err <= par_err_detected;
                                    frame_err  <= frame_err_detected | (rx_sync == 1'b0);
                                end
                            end else begin
                                tick_cnt <= tick_cnt + 1'b1;
                            end
                        end else if (tick_cnt == 4'd15) begin
                            tick_cnt <= 4'd0;
                            state    <= STOP2;
                        end else begin
                            tick_cnt <= tick_cnt + 1'b1;
                        end
                    end
                end

                STOP2: begin
                    rx_busy <= 1'b1;
                    if (tick) begin
                        if (tick_cnt == 4'd7) begin
                            // Sample stop bit 2: return to IDLE immediately at mid-stop
                            state        <= IDLE;
                            rx_busy      <= 1'b0;
                            rx_idle_seen <= rx_sync;
                            if (rx_done && !rx_read_clr) begin
                                overrun <= 1'b1;
                            end else begin
                                rx_data    <= masked_rx;
                                rx_done    <= 1'b1;
                                parity_err <= par_err_detected;
                                frame_err  <= frame_err_detected | (rx_sync == 1'b0);
                            end
                        end else begin
                            tick_cnt <= tick_cnt + 1'b1;
                        end
                    end
                end

                default: state <= IDLE;
            endcase
        end
    end

endmodule

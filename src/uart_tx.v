`timescale 1ns/1ps

module uart_tx (
    input  wire        pclk,
    input  wire        presetn,
    input  wire        soft_rst,
    input  wire        tick,
    input  wire        cts_n,
    input  wire [7:0]  tx_data,
    input  wire [1:0]  data_bits,
    input  wire        stop_bits,
    input  wire        parity_en,
    input  wire        parity_type,
    input  wire        tx_dis,
    input  wire        start_tx,
    output reg         tx,
    output reg         tx_done
);

    localparam IDLE     = 3'd0;
    localparam WAIT_CTS = 3'd1;
    localparam START    = 3'd2;
    localparam DATA     = 3'd3;
    localparam PARITY   = 3'd4;
    localparam STOP1    = 3'd5;
    localparam STOP2    = 3'd6;

    reg [2:0] state;
    reg [3:0] tick_cnt;
    reg [2:0] bit_idx;
    reg [7:0] shift_reg;
    reg       par_bit;

    // 2-FF Synchronizer for cts_n
    reg cts_meta, cts_sync;
    always @(posedge pclk or negedge presetn) begin
        if (!presetn) begin
            cts_meta <= 1'b1;
            cts_sync <= 1'b1;
        end else begin
            cts_meta <= cts_n;
            cts_sync <= cts_meta;
        end
    end

    wire [2:0] max_bits = (data_bits == 2'b00) ? 3'd4 :
                          (data_bits == 2'b01) ? 3'd5 :
                          (data_bits == 2'b10) ? 3'd6 : 3'd7;

    wire [7:0] masked_data = (data_bits == 2'b00) ? {3'b0, tx_data[4:0]} :
                             (data_bits == 2'b01) ? {2'b0, tx_data[5:0]} :
                             (data_bits == 2'b10) ? {1'b0, tx_data[6:0]} : tx_data[7:0];

    always @(posedge pclk or negedge presetn) begin
        if (!presetn) begin
            state     <= IDLE;
            tx        <= 1'b1;
            tx_done   <= 1'b1;
            tick_cnt  <= 4'd0;
            bit_idx   <= 3'd0;
            shift_reg <= 8'd0;
            par_bit   <= 1'b0;
        end else if (soft_rst) begin
            state     <= IDLE;
            tx        <= 1'b1;
            tx_done   <= 1'b1;
            tick_cnt  <= 4'd0;
            bit_idx   <= 3'd0;
            shift_reg <= 8'd0;
            par_bit   <= 1'b0;
        end else begin
            case (state)
                IDLE: begin
                    tx      <= 1'b1;
                    tx_done <= 1'b1;
                    if (start_tx && !tx_dis) begin
                        tx_done   <= 1'b0;
                        shift_reg <= masked_data;
                        par_bit   <= (parity_type == 1'b1) ? (^masked_data) : ~(^masked_data);
                        tick_cnt  <= 4'd0;
                        bit_idx   <= 3'd0;
                        state     <= WAIT_CTS;
                    end
                end

                WAIT_CTS: begin
                    tx      <= 1'b1;
                    tx_done <= 1'b0;
                    if (!cts_sync && tick) begin
                        tx       <= 1'b0;
                        tick_cnt <= 4'd0;
                        state    <= START;
                    end
                end

                START: begin
                    tx_done <= 1'b0;
                    if (tick) begin
                        if (tick_cnt == 4'd15) begin
                            tick_cnt <= 4'd0;
                            bit_idx  <= 3'd0;
                            tx       <= shift_reg[0];
                            state    <= DATA;
                        end else begin
                            tick_cnt <= tick_cnt + 1'b1;
                        end
                    end
                end

                DATA: begin
                    tx_done <= 1'b0;
                    if (tick) begin
                        if (tick_cnt == 4'd15) begin
                            tick_cnt <= 4'd0;
                            if (bit_idx == max_bits) begin
                                if (parity_en) begin
                                    tx    <= par_bit;
                                    state <= PARITY;
                                end else begin
                                    tx    <= 1'b1;
                                    state <= STOP1;
                                end
                            end else begin
                                bit_idx <= bit_idx + 1'b1;
                                tx      <= shift_reg[bit_idx + 3'd1];
                            end
                        end else begin
                            tick_cnt <= tick_cnt + 1'b1;
                        end
                    end
                end

                PARITY: begin
                    tx_done <= 1'b0;
                    if (tick) begin
                        if (tick_cnt == 4'd15) begin
                            tick_cnt <= 4'd0;
                            tx       <= 1'b1;
                            state    <= STOP1;
                        end else begin
                            tick_cnt <= tick_cnt + 1'b1;
                        end
                    end
                end

                STOP1: begin
                    tx_done <= 1'b0;
                    if (tick) begin
                        if (tick_cnt == 4'd15) begin
                            tick_cnt <= 4'd0;
                            tx       <= 1'b1;
                            if (stop_bits) begin
                                state <= STOP2;
                            end else begin
                                state   <= IDLE;
                                tx_done <= 1'b1;
                            end
                        end else begin
                            tick_cnt <= tick_cnt + 1'b1;
                        end
                    end
                end

                STOP2: begin
                    tx_done <= 1'b0;
                    if (tick) begin
                        if (tick_cnt == 4'd15) begin
                            tick_cnt <= 4'd0;
                            tx       <= 1'b1;
                            state    <= IDLE;
                            tx_done  <= 1'b1;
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

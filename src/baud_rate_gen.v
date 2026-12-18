`timescale 1ns/1ps

module baud_rate_gen (
    input  wire        pclk,
    input  wire        presetn,
    input  wire        soft_rst,
    input  wire [11:0] div_int,
    input  wire [3:0]  div_frac,
    output reg         tick
);

    reg [12:0] cnt;
    reg [4:0]  acc; // 5-bit accumulator: acc[3:0] is remainder, acc[4] is carry

    wire carry = acc[4];
    wire [12:0] limit = {1'b0, div_int} + {12'd0, carry};

    always @(posedge pclk or negedge presetn) begin
        if (!presetn) begin
            cnt  <= 13'd0;
            acc  <= 5'd0;
            tick <= 1'b0;
        end else if (soft_rst) begin
            cnt  <= 13'd0;
            acc  <= 5'd0;
            tick <= 1'b0;
        end else begin
            if (cnt >= limit - 13'd1) begin
                cnt  <= 13'd0;
                tick <= 1'b1;
                acc  <= {1'b0, acc[3:0]} + {1'b0, div_frac};
            end else begin
                cnt  <= cnt + 13'd1;
                tick <= 1'b0;
            end
        end
    end

endmodule

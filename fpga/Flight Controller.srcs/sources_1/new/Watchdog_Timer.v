`timescale 1ns / 1ps

module Watchdog_Timer #(
    parameter integer TIMEOUT_CYCLES = 1_350_000
) (
    input  wire clk,
    input  wire rst_n,
    input  wire kick,
    output reg  timeout
);

    localparam integer COUNT_BITS = (TIMEOUT_CYCLES > 1) ? $clog2(TIMEOUT_CYCLES) : 1;
    reg [COUNT_BITS-1:0] count;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            count   <= 0;
            timeout <= 1'b1;
        end else if (kick) begin
            count   <= 0;
            timeout <= 1'b0;
        end else if (!timeout) begin
            if (count == TIMEOUT_CYCLES - 1)
                timeout <= 1'b1;
            else
                count <= count + 1'b1;
        end
    end
endmodule

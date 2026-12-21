`timescale 1ns / 1ps

module Debouncer #(
    parameter integer CLK_FREQ = 27_000_000,
    parameter integer DEBOUNCE_MS = 5
) (
    input  wire clk,
    input  wire rst_n,
    input  wire btn_in,
    output wire btn_out
);

    localparam integer CYCLES = (CLK_FREQ / 1000) * DEBOUNCE_MS;
    localparam integer COUNT_BITS = (CYCLES > 1) ? $clog2(CYCLES) : 1;
    (* ASYNC_REG = "TRUE" *) reg [1:0] sync_btn;
    reg [COUNT_BITS-1:0] count;
    wire timer_reset;
    wire timer_done = (count == CYCLES - 1);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            sync_btn <= 2'b00;
        else
            sync_btn <= {sync_btn[0], btn_in};
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            count <= 0;
        else if (timer_reset)
            count <= 0;
        else if (!timer_done)
            count <= count + 1'b1;
    end

    Delayed_Debouncer_FSM u_debounce (
        .noise(sync_btn[1]),
        .timer_done(timer_done),
        .clk(clk),
        .reset_n(rst_n),
        .timer_reset(timer_reset),
        .debounced(btn_out)
    );
endmodule

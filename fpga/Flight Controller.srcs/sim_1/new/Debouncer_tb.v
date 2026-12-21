`timescale 1ns / 1ps

module Debouncer_tb #(parameter STANDALONE = 1)(output reg done = 0);
    reg clk = 0;
    initial while (!done) #5 clk = ~clk;

    reg rst_n=0, btn=0;
    wire debounced;
    Debouncer #(.CLK_FREQ(4000),.DEBOUNCE_MS(2)) dut(clk,rst_n,btn,debounced);

    initial begin
        repeat(2) @(negedge clk); rst_n=1;
        btn=1; repeat(3) @(negedge clk); btn=0;
        repeat(15) begin @(negedge clk); if(debounced !== 0) $fatal(1,"Debouncer accepted bounce"); end
        btn=1; repeat(5) begin @(negedge clk); if(debounced !== 0) $fatal(1,"Debouncer asserted early"); end
        repeat(10) @(negedge clk); if(debounced !== 1) $fatal(1,"Debouncer missing assertion");
        btn=0; repeat(3) @(negedge clk); btn=1;
        repeat(15) begin @(negedge clk); if(debounced !== 1) $fatal(1,"Debouncer accepted release bounce"); end
        btn=0; repeat(5) begin @(negedge clk); if(debounced !== 1) $fatal(1,"Debouncer released early"); end
        repeat(10) @(negedge clk); if(debounced !== 0) $fatal(1,"Debouncer missing release");
        $display("PASS: Debouncer_tb");
        done = 1;
        if (STANDALONE) $finish;
    end

    initial begin
        #1000000;
        if (!done) $fatal(1, "Debouncer_tb timed out");
    end
endmodule

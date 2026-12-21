`timescale 1ns / 1ps

module BaudRateGen_tb #(parameter STANDALONE = 1)(output reg done = 0);
    reg clk = 0;
    initial while (!done) #5 clk = ~clk;

    reg rst_n=0;
    wire tick3,tick300;
    integer i;
    BaudRateGen #(.FINAL_VALUE(3)) dut(clk,rst_n,tick3);
    BaudRateGen #(.FINAL_VALUE(300)) long_divisor(clk,rst_n,tick300);

    initial begin
        repeat(3) @(negedge clk); rst_n=1;
        for(i=1;i<=602;i=i+1) begin
            @(negedge clk);
            if(tick3 !== ((i%4)==3)) $fatal(1,"BaudRateGen short divisor cycle %d",i);
            if(tick300 !== ((i%301)==300)) $fatal(1,"BaudRateGen long divisor cycle %d",i);
        end
        rst_n=0; @(negedge clk);
        if(tick3 !== 0 || tick300 !== 0) $fatal(1,"BaudRateGen reset");
        $display("PASS: BaudRateGen_tb");
        done = 1;
        if (STANDALONE) $finish;
    end

    initial begin
        #1000000;
        if (!done) $fatal(1, "BaudRateGen_tb timed out");
    end
endmodule

`timescale 1ns / 1ps

module Failsafe_Controller_tb #(parameter STANDALONE = 1)(output reg done = 0);
    reg clk = 0;
    initial while (!done) #5 clk = ~clk;

    reg rst_n=0,armed=0,state_fault=0,wdt=0,kill_sw=0,estop=0;
    wire [9:0] a,b,c,d;
    wire en,fault;
    Failsafe_Controller dut(clk,rst_n,armed,state_fault,wdt,kill_sw,estop,
        10'd1,10'd200,10'd500,10'd1023,a,b,c,d,en,fault);
    task check;
        input expect_en,expect_fault;
        begin @(negedge clk);
            if(en!==expect_en || fault!==expect_fault) $fatal(1,"Failsafe status");
            if(expect_en) begin
                if({a,b,c,d}!=={10'd1,10'd200,10'd500,10'd1023}) $fatal(1,"Failsafe enabled outputs");
            end else if({a,b,c,d}!==40'd0) $fatal(1,"Failsafe nonzero output under fault/disarm");
        end
    endtask

    initial begin
        repeat(2) @(negedge clk); rst_n=1; check(0,0);
        armed=1; check(1,0);
        wdt=1; check(0,1); wdt=0; check(1,0);
        kill_sw=1; check(0,1); kill_sw=0; check(1,0);
        estop=1; check(0,1); estop=0; check(1,0);
        state_fault=1; check(0,1); state_fault=0; check(1,0);
        armed=0; check(0,0);
        $display("PASS: Failsafe_Controller_tb");
        done = 1;
        if (STANDALONE) $finish;
    end

    initial begin
        #1000000;
        if (!done) $fatal(1, "Failsafe_Controller_tb timed out");
    end
endmodule

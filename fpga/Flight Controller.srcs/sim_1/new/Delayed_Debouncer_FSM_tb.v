`timescale 1ns / 1ps

module Delayed_Debouncer_FSM_tb #(parameter STANDALONE = 1)(output reg done = 0);
    reg clk = 0;
    initial while (!done) #5 clk = ~clk;

    reg rst_n=0, noise=0, timer_done=0;
    wire timer_reset, debounced;
    Delayed_Debouncer_FSM dut(noise,timer_done,clk,rst_n,timer_reset,debounced);
    task expect_state;
        input expected_reset, expected_debounced;
        begin
            @(negedge clk);
            if({timer_reset,debounced} !== {expected_reset,expected_debounced})
                $fatal(1,"Debouncer FSM timer=%b output=%b",timer_reset,debounced);
        end
    endtask

    initial begin
        repeat(2) @(negedge clk); rst_n=1; expect_state(1,0);
        noise=1; expect_state(0,0);
        noise=0; expect_state(1,0);
        noise=1; expect_state(0,0); repeat(4) expect_state(0,0);
        timer_done=1; expect_state(1,1); timer_done=0;
        noise=0; expect_state(0,1);
        noise=1; expect_state(1,1);
        noise=0; expect_state(0,1); timer_done=1; expect_state(1,0);
        $display("PASS: Delayed_Debouncer_FSM_tb");
        done = 1;
        if (STANDALONE) $finish;
    end

    initial begin
        #1000000;
        if (!done) $fatal(1, "Delayed_Debouncer_FSM_tb timed out");
    end
endmodule

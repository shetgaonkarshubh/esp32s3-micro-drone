`timescale 1ns / 1ps

module Arming_FSM_tb #(parameter STANDALONE = 1)(output reg done = 0);
    reg clk = 0;
    initial while (!done) #5 clk = ~clk;

    reg rst_n=0,valid=0,arm=0,estop=0,clear=0,wdt=1,kill_sw=0,zero=1;
    wire [1:0] state;
    wire armed,failsafe;
    Arming_FSM dut(clk,rst_n,valid,arm,estop,clear,wdt,kill_sw,zero,state,armed,failsafe);
    task expect_state;
        input [1:0] expected;
        begin repeat(3) @(negedge clk);
            if(state!==expected || armed!==(expected==2) || failsafe!==(expected==3))
                $fatal(1,"Arming FSM state %b expected %b",state,expected);
        end
    endtask
    task packet;
        begin valid=1; @(negedge clk); valid=0; end
    endtask

    initial begin
        repeat(2) @(negedge clk); rst_n=1; expect_state(0);
        wdt=0; arm=1; packet; expect_state(0);
        arm=0; zero=0; packet; expect_state(0);
        zero=1; expect_state(1);
        arm=1; zero=0; expect_state(1);
        zero=1; expect_state(2);
        arm=0; expect_state(1); arm=1; expect_state(2);
        wdt=1; expect_state(3); wdt=0; arm=0; clear=1; expect_state(3);
        packet; expect_state(1);
        clear=0; arm=1; expect_state(2);
        estop=1; expect_state(3); estop=0; arm=0; expect_state(3);
        clear=1; zero=0; expect_state(3); zero=1; expect_state(1);
        clear=0; kill_sw=1; expect_state(3);
        $display("PASS: Arming_FSM_tb");
        done = 1;
        if (STANDALONE) $finish;
    end

    initial begin
        #1000000;
        if (!done) $fatal(1, "Arming_FSM_tb timed out");
    end
endmodule

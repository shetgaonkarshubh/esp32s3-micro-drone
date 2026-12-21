`timescale 1ns / 1ps

module Watchdog_Timer_tb #(parameter STANDALONE = 1)(output reg done = 0);
    reg clk = 0;
    initial while (!done) #5 clk = ~clk;

    reg rst_n=0, kick=0;
    wire timed_out;
    integer i;
    Watchdog_Timer #(.TIMEOUT_CYCLES(5)) dut(clk,rst_n,kick,timed_out);
    task send_kick;
        begin kick=1; @(negedge clk); kick=0;
            if(timed_out !== 0) $fatal(1,"Watchdog failed to clear");
        end
    endtask

    initial begin
        repeat(2) @(negedge clk); rst_n=1;
        if(timed_out !== 1) $fatal(1,"Watchdog reset must require valid link");
        send_kick;
        for(i=1;i<=4;i=i+1) begin @(negedge clk); if(timed_out !== 0) $fatal(1,"Watchdog expired early"); end
        send_kick;
        for(i=1;i<=5;i=i+1) begin @(negedge clk); if(timed_out !== (i==5)) $fatal(1,"Watchdog timeout at cycle %d",i); end
        repeat(15) @(negedge clk); if(timed_out !== 1) $fatal(1,"Watchdog not sticky");
        send_kick; rst_n=0; @(negedge clk);
        if(timed_out !== 1) $fatal(1,"Watchdog reset");
        $display("PASS: Watchdog_Timer_tb");
        done = 1;
        if (STANDALONE) $finish;
    end

    initial begin
        #1000000;
        if (!done) $fatal(1, "Watchdog_Timer_tb timed out");
    end
endmodule

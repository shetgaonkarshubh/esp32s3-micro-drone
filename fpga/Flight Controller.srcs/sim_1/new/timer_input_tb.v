`timescale 1ns / 1ps

module timer_input_tb #(parameter STANDALONE = 1)(output reg done = 0);
    reg clk = 0;
    initial while (!done) #5 clk = ~clk;

    reg rst_n=0, enable=0;
    reg [3:0] terminal=3;
    wire timer_done;
    integer i;
    timer_input #(.BITS(4)) dut(clk,rst_n,enable,terminal,timer_done);
    task check_count;
        input integer cycles;
        begin
            for(i=1;i<=cycles;i=i+1) begin
                @(negedge clk);
                if(timer_done !== (i==cycles)) $fatal(1,"timer_input cycle %d of %d",i,cycles);
            end
            @(negedge clk);
            if(timer_done !== 0) $fatal(1,"timer_input did not roll over");
        end
    endtask

    initial begin
        repeat(2) @(negedge clk); rst_n=1;
        repeat(5) @(negedge clk);
        if(timer_done !== 0) $fatal(1,"timer_input ran while disabled");
        enable=1; check_count(3); check_count(3);
        terminal=7; check_count(7);
        enable=0; repeat(4) @(negedge clk);
        if(timer_done !== 0) $fatal(1,"timer_input enable");
        rst_n=0; terminal=0; @(negedge clk);
        if(timer_done !== 1) $fatal(1,"timer_input terminal zero");
        $display("PASS: timer_input_tb");
        done = 1;
        if (STANDALONE) $finish;
    end

    initial begin
        #1000000;
        if (!done) $fatal(1, "timer_input_tb timed out");
    end
endmodule

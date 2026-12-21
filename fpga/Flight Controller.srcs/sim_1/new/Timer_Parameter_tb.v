`timescale 1ns / 1ps

module Timer_Parameter_tb #(parameter STANDALONE = 1)(output reg done = 0);
    reg clk = 0;
    initial while (!done) #5 clk = ~clk;

    reg rst_n=0, enable=0;
    wire done8, done1;
    integer i;
    Timer_Parameter #(.FINAL_VALUE(8)) dut(clk,rst_n,enable,done8);
    Timer_Parameter #(.FINAL_VALUE(1)) short_timer(clk,rst_n,enable,done1);

    initial begin
        repeat(3) @(negedge clk); rst_n=1;
        repeat(3) @(negedge clk);
        if(done8 !== 0 || done1 !== 0) $fatal(1,"Timer_Parameter disabled");
        enable=1;
        for(i=1;i<=18;i=i+1) begin
            @(negedge clk);
            if(done8 !== ((i%9)==8)) $fatal(1,"Timer_Parameter terminal 8 at cycle %d",i);
            if(done1 !== ((i%2)==1)) $fatal(1,"Timer_Parameter terminal 1 at cycle %d",i);
        end
        enable=0; repeat(4) @(negedge clk);
        if(done8 !== 0 || done1 !== 0) $fatal(1,"Timer_Parameter held phase");
        $display("PASS: Timer_Parameter_tb");
        done = 1;
        if (STANDALONE) $finish;
    end

    initial begin
        #1000000;
        if (!done) $fatal(1, "Timer_Parameter_tb timed out");
    end
endmodule

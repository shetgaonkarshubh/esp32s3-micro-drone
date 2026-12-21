`timescale 1ns / 1ps

module Edge_detector_tb #(parameter STANDALONE = 1)(output reg done = 0);
    reg clk = 0;
    initial while (!done) #5 clk = ~clk;

    reg rst_n=0, level=0;
    wire p,n,any_edge;
    Edge_detector dut(level,clk,rst_n,p,n,any_edge);
    task check_edge;
        input value, expected_p, expected_n;
        begin
            @(negedge clk); level=value; #1;
            if({p,n,any_edge} !== {expected_p,expected_n,(expected_p|expected_n)})
                $fatal(1,"Edge_detector wrong pulse %b%b%b",p,n,any_edge);
            @(negedge clk);
            if({p,n,any_edge} !== 3'b000) $fatal(1,"Edge_detector pulse longer than one cycle");
        end
    endtask

    initial begin
        repeat(3) @(negedge clk); rst_n=1;
        check_edge(0,0,0); check_edge(1,1,0); check_edge(1,0,0);
        check_edge(0,0,1); check_edge(0,0,0); check_edge(1,1,0);
        $display("PASS: Edge_detector_tb");
        done = 1;
        if (STANDALONE) $finish;
    end

    initial begin
        #1000000;
        if (!done) $fatal(1, "Edge_detector_tb timed out");
    end
endmodule

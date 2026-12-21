`timescale 1ns / 1ps

module FIFO_Buffer_tb #(parameter STANDALONE = 1)(output reg done = 0);
    reg clk = 0;
    initial while (!done) #5 clk = ~clk;

    reg rst_n=0, rd=0, wr=0;
    reg [7:0] din=0;
    wire [7:0] dout;
    wire full,empty;
    integer i;
    FIFO_Buffer #(.ADDR_WIDTH(2)) dut(clk,rst_n,rd,wr,full,empty,din,dout);
    task push;
        input [7:0] value;
        begin wr=1; din=value; @(negedge clk); wr=0; end
    endtask
    task pop;
        input [7:0] value;
        begin rd=1; @(negedge clk); rd=0;
            if(dout !== value) $fatal(1,"FIFO expected %h got %h",value,dout);
        end
    endtask

    initial begin
        repeat(2) @(negedge clk); rst_n=1;
        if(!empty || full) $fatal(1,"FIFO reset flags");
        for(i=0;i<4;i=i+1) push(8'h20+i);
        if(!full || empty) $fatal(1,"FIFO full flags");
        push(8'hff); if(!full) $fatal(1,"FIFO overflow changed occupancy");
        pop(8'h20); pop(8'h21);
        push(8'h24); push(8'h25);
        pop(8'h22); pop(8'h23); pop(8'h24); pop(8'h25);
        if(!empty || full) $fatal(1,"FIFO did not drain");
        rd=1; @(negedge clk); rd=0;
        if(!empty || dout !== 8'h25) $fatal(1,"FIFO underflow changed data");
        push(8'h31);
        rd=1; wr=1; din=8'h32; @(negedge clk); rd=0; wr=0;
        if(empty || dout !== 8'h31) $fatal(1,"FIFO simultaneous transfer");
        pop(8'h32); if(!empty) $fatal(1,"FIFO simultaneous count");
        push(8'h99); rst_n=0; @(negedge clk);
        if(!empty || full) $fatal(1,"FIFO reset while occupied");
        $display("PASS: FIFO_Buffer_tb");
        done = 1;
        if (STANDALONE) $finish;
    end

    initial begin
        #1000000;
        if (!done) $fatal(1, "FIFO_Buffer_tb timed out");
    end
endmodule

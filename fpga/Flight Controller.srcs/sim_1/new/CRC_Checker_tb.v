`timescale 1ns / 1ps

module CRC_Checker_tb #(parameter STANDALONE = 1)(output reg done = 0);
    reg clk = 0;
    initial while (!done) #5 clk = ~clk;

    reg rst_n=0, init=0, en=0;
    reg [7:0] data_in=0;
    wire [7:0] crc;
    integer i;
    CRC_Checker dut(clk,rst_n,init,en,data_in,crc);
    task load;
        input [7:0] byte_value;
        begin
            @(negedge clk); en=1; data_in=byte_value;
            @(negedge clk); en=0;
        end
    endtask

    initial begin
        repeat(2) @(negedge clk); rst_n=1;
        if(crc !== 8'h00) $fatal(1,"CRC reset");
        for(i=49;i<=57;i=i+1) load(i[7:0]);
        if(crc !== 8'hf4) $fatal(1,"CRC-8 check vector got %h expected F4",crc);
        repeat(3) @(negedge clk); if(crc !== 8'hf4) $fatal(1,"CRC did not hold");
        init=1; en=1; data_in=8'hff; @(negedge clk);
        if(crc !== 0) $fatal(1,"CRC initialisation priority");
        init=0; en=0; load(8'h01);
        if(crc !== 8'h07) $fatal(1,"CRC byte 01");
        $display("PASS: CRC_Checker_tb");
        done = 1;
        if (STANDALONE) $finish;
    end

    initial begin
        #1000000;
        if (!done) $fatal(1, "CRC_Checker_tb timed out");
    end
endmodule

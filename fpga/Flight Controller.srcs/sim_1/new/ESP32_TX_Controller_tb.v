`timescale 1ns / 1ps

module ESP32_TX_Controller_tb #(parameter STANDALONE = 1)(output reg done = 0);
    reg clk = 0;
    initial while (!done) #5 clk = ~clk;

    reg rst_n=0,wdt=1,fault=1,kill_sw=0,crc_pulse=0,full=1;
    reg [1:0] state=2;
    reg [7:0] count=8'h37;
    wire [7:0] din;
    wire wr;
    reg [7:0] captured[0:17];
    integer captured_count=0;
    ESP32_TX_Controller #(.CLK_FREQ(1000),.TX_RATE_HZ(10)) dut(
        .clk(clk),.rst_n(rst_n),.arm_state(state),.wdt_timeout(wdt),
        .failsafe_active(fault),.kill_sw(kill_sw),.crc_err_pulse(crc_pulse),
        .rx_err_cnt(count),.tx_fifo_full(full),.tx_fifo_din(din),.tx_fifo_wr_en(wr));
    always @(posedge clk) if(rst_n && wr) begin
        if(full) $fatal(1,"TX controller wrote while FIFO full");
        captured[captured_count]=din; captured_count=captured_count+1;
    end

    function [7:0] crc_byte;
        input [7:0] previous, value;
        reg [7:0] c;
        integer i;
        begin
            c=previous^value;
            for(i=0;i<8;i=i+1) c=c[7] ? ((c<<1)^8'h07) : (c<<1);
            crc_byte=c;
        end
    endfunction

    task check_frame;
        input integer start;
        input [7:0] status,error,seq;
        reg [7:0] crc;
        begin
            crc=crc_byte(crc_byte(crc_byte(0,status),error),seq);
            if(captured[start]!==8'h55 || captured[start+1]!==8'haa ||
               captured[start+2]!==status || captured[start+3]!==error ||
               captured[start+4]!==seq || captured[start+5]!==crc)
                $fatal(1,"TX frame %d wrong header, snapshot, sequence or CRC",start);
        end
    endtask

    initial begin
        repeat(3) @(negedge clk); rst_n=1;
        crc_pulse=1; @(negedge clk); crc_pulse=0;
        repeat(120) @(negedge clk);
        if(captured_count!=0) $fatal(1,"TX backpressure ignored");
        state=1; wdt=0; fault=0; count=8'h84;
        full=0; wait(captured_count==2); @(negedge clk); full=1;
        repeat(7) @(negedge clk);
        if(captured_count!=2) $fatal(1,"TX mid-frame backpressure");
        full=0; wait(captured_count==6); @(negedge clk); check_frame(0,8'h2e,8'h37,0);
        wait(captured_count==12); @(negedge clk); check_frame(6,8'h01,8'h84,1);
        $display("PASS: ESP32_TX_Controller_tb");
        done = 1;
        if (STANDALONE) $finish;
    end

    initial begin
        #1000000;
        if (!done) $fatal(1, "ESP32_TX_Controller_tb timed out");
    end
endmodule

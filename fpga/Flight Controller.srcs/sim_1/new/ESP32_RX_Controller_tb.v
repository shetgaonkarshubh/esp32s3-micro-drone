`timescale 1ns / 1ps

module ESP32_RX_Controller_tb #(parameter STANDALONE = 1)(output reg done = 0);
    reg clk = 0;
    initial while (!done) #5 clk = ~clk;

    wire sync_done,fwft_done;
    ESP32_RX_Controller_tb_case #(.SYNC(1)) sync_case(clk,sync_done);
    ESP32_RX_Controller_tb_case #(.SYNC(0)) fwft_case(clk,fwft_done);

    initial begin
        wait(sync_done && fwft_done);
        $display("PASS: ESP32_RX_Controller_tb");
        done = 1;
        if (STANDALONE) $finish;
    end

    initial begin
        #1000000;
        if (!done) $fatal(1, "ESP32_RX_Controller_tb timed out");
    end
endmodule

module ESP32_RX_Controller_tb_case #(parameter SYNC=1)(input clk,output reg done=0);
    reg rst_n=0;
    reg [7:0] queue[0:127];
    integer write_index=0,read_index=0,packets=0,crc_errors=0;
    reg [7:0] sync_dout=0;
    wire empty=(read_index==write_index);
    wire [7:0] dout=SYNC ? sync_dout : queue[read_index];
    wire rd,arm,estop,clear,pkt_valid,crc_error;
    wire [9:0] a,b,c,d;
    wire [7:0] error_count;
    reg [7:0] crc;
    ESP32_RX_Controller #(.CLK_FREQ(100_000),.BYTE_TIMEOUT_MS(1),.FIFO_SYNC_READ(SYNC)) dut(
        .clk(clk),.rst_n(rst_n),.rx_fifo_dout(dout),.rx_fifo_empty(empty),.rx_fifo_rd_en(rd),
        .arm_req(arm),.estop_req(estop),.clear_fault_req(clear),
        .m1_cmd(a),.m2_cmd(b),.m3_cmd(c),.m4_cmd(d),
        .pkt_valid(pkt_valid),.crc_err(crc_error),.rx_err_cnt(error_count));
    always @(posedge clk) if(rst_n) begin
        if(rd && !empty) begin sync_dout<=queue[read_index]; read_index<=read_index+1; end
        if(pkt_valid) packets=packets+1;
        if(crc_error) crc_errors=crc_errors+1;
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
    task put;
        input [7:0] value;
        begin queue[write_index]=value; write_index=write_index+1; end
    endtask
    task payload;
        input [7:0] flags;
        input [15:0] a16,b16,c16,d16;
        begin
            put(flags); crc=crc_byte(0,flags);
            put(a16[7:0]); crc=crc_byte(crc,a16[7:0]);
            put(a16[15:8]); crc=crc_byte(crc,a16[15:8]);
            put(b16[7:0]); crc=crc_byte(crc,b16[7:0]);
            put(b16[15:8]); crc=crc_byte(crc,b16[15:8]);
            put(c16[7:0]); crc=crc_byte(crc,c16[7:0]);
            put(c16[15:8]); crc=crc_byte(crc,c16[15:8]);
            put(d16[7:0]); crc=crc_byte(crc,d16[7:0]);
            put(d16[15:8]); crc=crc_byte(crc,d16[15:8]);
        end
    endtask
    task drain;
        begin #1; wait(empty); repeat(8) @(negedge clk); end
    endtask
    initial begin
        repeat(3) @(negedge clk); rst_n=1;
        put(8'h19); put(8'haa); put(8'haa); put(8'h55);
        payload(8'h05,16'd1,16'd512,16'd1023,16'd2000);
        drain;
        if(packets!=0 || {a,b,c,d}!==0) $fatal(1,"RX committed before CRC mode %d",SYNC);
        put(crc); drain;
        if(packets!=1 || {arm,estop,clear}!==3'b101 ||
           {a,b,c,d}!=={10'd1,10'd512,10'd1023,10'd1023})
            $fatal(1,"RX valid packet/clamp mode %d",SYNC);
        put(8'haa); put(8'h55); payload(8'h02,0,0,0,0); put(crc^8'h01); drain;
        if(packets!=1 || crc_errors!=1 || error_count!==1 || a!==1 || b!==512 ||
           {arm,estop,clear}!==3'b101) $fatal(1,"RX CRC reject mode %d",SYNC);
        put(8'haa); put(8'h55); put(8'h04); drain;
        repeat(110) @(negedge clk);
        if(error_count!==2 || packets!=1 || crc_errors!=1) $fatal(1,"RX inter-byte timeout mode %d",SYNC);
        put(8'haa); put(8'h55); payload(8'h02,16'd123,16'd456,16'd789,16'd987);
        put(crc); drain;
        if(packets!=2 || {arm,estop,clear}!==3'b010 ||
           {a,b,c,d}!=={10'd123,10'd456,10'd789,10'd987})
            $fatal(1,"RX recovery after timeout mode %d",SYNC);
        done=1;
    end
endmodule

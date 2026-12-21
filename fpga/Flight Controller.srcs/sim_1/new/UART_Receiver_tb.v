`timescale 1ns / 1ps

module UART_Receiver_tb #(parameter STANDALONE = 1)(output reg done = 0);
    reg clk = 0;
    initial while (!done) #5 clk = ~clk;

    wire case_plain,case_parity;
    UART_Receiver_tb_case #(.PARITY(0)) plain(clk,case_plain);
    UART_Receiver_tb_case #(.PARITY(1)) parity(clk,case_parity);

    initial begin
        wait(case_plain && case_parity);
        $display("PASS: UART_Receiver_tb");
        done = 1;
        if (STANDALONE) $finish;
    end

    initial begin
        #1000000;
        if (!done) $fatal(1, "UART_Receiver_tb timed out");
    end
endmodule

module UART_Receiver_tb_case #(parameter PARITY=0)(input clk, output reg done=0);
    reg rst_n=0,rx=1;
    wire received, parity_bit, parity_error;
    wire [7:0] data_out;
    integer received_count=0;
    reg [7:0] last_byte;
    UART_Receiver #(.PARITY_ENABLE(PARITY)) dut(
        .rx(rx),.clk(clk),.reset_n(rst_n),.s_tick(1'b1),
        .parityBitR(parity_bit),.rx_done_tick(received),
        .rx_dout(data_out),.ParityError(parity_error));
    always @(posedge clk) if(rst_n && received) begin
        received_count=received_count+1;
        last_byte=data_out;
    end
    task bit_value;
        input value;
        begin rx=value; repeat(16) @(negedge clk); end
    endtask
    task frame;
        input [7:0] value;
        input bad_parity,bad_stop;
        integer i;
        begin
            bit_value(0);
            for(i=0;i<8;i=i+1) bit_value(value[i]);
            if(PARITY) bit_value((^value)^bad_parity);
            bit_value(!bad_stop);
            rx=1; repeat(25) @(negedge clk);
        end
    endtask
    initial begin
        repeat(3) @(negedge clk); rst_n=1;
        frame(8'h00,0,0);
        if(received_count!=1 || last_byte!==0) $fatal(1,"RX zero frame parity=%d",PARITY);
        frame(8'ha5,0,0);
        if(received_count!=2 || last_byte!==8'ha5) $fatal(1,"RX data frame parity=%d",PARITY);
        frame(8'hff,0,0);
        if(received_count!=3 || last_byte!==8'hff) $fatal(1,"RX FF frame parity=%d",PARITY);
        if(PARITY) begin
            frame(8'h91,1,0);
            if(received_count!=3 || parity_error!==1) $fatal(1,"RX accepted bad parity");
        end
        frame(8'h42,0,1);
        if(received_count!=3) $fatal(1,"RX accepted invalid stop bit");
        rx=0; repeat(3) @(negedge clk); rx=1; repeat(180) @(negedge clk);
        if(received_count!=3) $fatal(1,"RX accepted short start glitch");
        frame(8'h96,0,0);
        if(received_count!=4 || last_byte!==8'h96) $fatal(1,"RX recovery parity=%d",PARITY);
        done=1;
    end
endmodule

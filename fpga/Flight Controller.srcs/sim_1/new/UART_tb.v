`timescale 1ns / 1ps

module UART_tb #(parameter STANDALONE = 1)(output reg done = 0);
    reg clk = 0;
    initial while (!done) #5 clk = ~clk;

    reg rst_n=0,start=0;
    reg [7:0] data_in=0;
    wire tx,received,sent;
    wire [7:0] data_out;
    integer rx_count=0,tx_count=0;
    reg [7:0] last_byte;
    UART #(.FINAL_VALUE(3)) dut(
        .clk(clk),.reset_n(rst_n),.rx(tx),.rx_done_tick(received),
        .rx_dout(data_out),.tx_din(data_in),.tx_start(start),.tx(tx),.tx_done_tick(sent));
    always @(posedge clk) if(rst_n) begin
        if(received) begin rx_count=rx_count+1; last_byte=data_out; end
        if(sent) tx_count=tx_count+1;
    end
    task send;
        input [7:0] value;
        input integer count;
        begin
            data_in=value; start=1; @(negedge clk); start=0;
            repeat(740) @(negedge clk);
            if(rx_count!=count || tx_count!=count || last_byte!==value)
                $fatal(1,"UART loopback/divisor rx=%d tx=%d byte=%h",rx_count,tx_count,last_byte);
        end
    endtask

    initial begin
        repeat(3) @(negedge clk); rst_n=1;
        send(8'h00,1); send(8'h95,2); send(8'hff,3);
        $display("PASS: UART_tb");
        done = 1;
        if (STANDALONE) $finish;
    end

    initial begin
        #1000000;
        if (!done) $fatal(1, "UART_tb timed out");
    end
endmodule

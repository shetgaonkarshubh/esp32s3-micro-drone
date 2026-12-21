`timescale 1ns / 1ps

module UART_FIFO_Top_tb #(parameter STANDALONE = 1)(output reg done = 0);
    reg clk = 0;
    initial while (!done) #18.5185 clk = ~clk;

    reg rst_n=0,rd=0,wr=0;
    reg [7:0] din=0;
    wire tx,empty,full;
    wire [7:0] dout;
    integer i,j;
    reg full_seen=0;
    UART_FIFO_Top #(.FIFO_ADDR_WIDTH(2)) dut(
        .clk(clk),.rst_n(rst_n),.rx(tx),.tx(tx),
        .rd_uart(rd),.r_data(dout),.rx_empty(empty),.wr_uart(wr),.w_data(din),.tx_full(full));
    always @(posedge clk) if(full) full_seen<=1;

    initial begin
        repeat(3) @(negedge clk); rst_n=1;
        fork
            begin
                for(i=0;i<16;i=i+1) begin
                    @(negedge clk); while(full) @(negedge clk);
                    din=8'h40+i; wr=1; @(negedge clk); wr=0;
                end
            end
            begin
                for(j=0;j<16;j=j+1) begin
                    wait(!empty);
                    @(negedge clk); rd=1; @(negedge clk); rd=0;
                    if(dout!==(8'h40+j[7:0])) $fatal(1,"UART FIFO loopback index %d value %h",j,dout);
                end
            end
        join
        if(!full_seen || !empty) $fatal(1,"UART FIFO missing backpressure or empty");
        repeat(20) @(negedge clk);
        if(tx!==1) $fatal(1,"UART FIFO TX did not return idle");
        $display("PASS: UART_FIFO_Top_tb");
        done = 1;
        if (STANDALONE) $finish;
    end

    initial begin
        #3000000;
        if (!done) $fatal(1, "UART_FIFO_Top_tb timed out");
    end
endmodule

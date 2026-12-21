`timescale 1ns / 1ps

module UART_Transmitter_tb #(parameter STANDALONE = 1)(output reg done = 0);
    reg clk = 0;
    initial while (!done) #5 clk = ~clk;

    wire case_plain,case_parity;
    UART_Transmitter_tb_case #(.PARITY(0)) plain(clk,case_plain);
    UART_Transmitter_tb_case #(.PARITY(1)) parity(clk,case_parity);

    initial begin
        wait(case_plain && case_parity);
        $display("PASS: UART_Transmitter_tb");
        done = 1;
        if (STANDALONE) $finish;
    end

    initial begin
        #1000000;
        if (!done) $fatal(1, "UART_Transmitter_tb timed out");
    end
endmodule

module UART_Transmitter_tb_case #(parameter PARITY=0)(input clk, output reg done=0);
    reg rst_n=0, start=0;
    reg [7:0] data_in=0;
    wire tx, sent, parity_bit;
    integer sent_count=0;
    UART_Transmitter #(.PARITY_ENABLE(PARITY)) dut(
        .s_tick(1'b1),.tx_din(data_in),.tx_start(start),.reset_n(rst_n),
        .clk(clk),.parityBitT(parity_bit),.tx(tx),.tx_done_tick(sent));
    always @(posedge clk) if(rst_n && sent) sent_count=sent_count+1;
    task check_bit;
        input value;
        begin
            repeat(8) @(negedge clk);
            if(tx!==value) $fatal(1,"TX wrong bit parity=%d tx=%b expected=%b",PARITY,tx,value);
            repeat(8) @(negedge clk);
        end
    endtask
    task frame;
        input [7:0] value;
        integer i;
        begin
            data_in=value; start=1;
            @(negedge clk); start=0; data_in=~value;
            check_bit(0);
            for(i=0;i<8;i=i+1) check_bit(value[i]);
            if(PARITY) check_bit(^value);
            check_bit(1);
            if(tx!==1) $fatal(1,"TX failed idle");
        end
    endtask
    initial begin
        repeat(3) @(negedge clk); rst_n=1;
        if(tx!==1) $fatal(1,"TX reset idle");
        frame(8'ha6); if(sent_count!=1) $fatal(1,"TX first done pulse");
        frame(8'h01); if(sent_count!=2) $fatal(1,"TX second done pulse");
        frame(8'hff); if(sent_count!=3) $fatal(1,"TX third done pulse");
        repeat(20) @(negedge clk);
        if(sent_count!=3 || tx!==1) $fatal(1,"TX spurious completion");
        done=1;
    end
endmodule

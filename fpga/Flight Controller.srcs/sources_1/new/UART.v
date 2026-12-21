`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 11/06/2026 11:40:56 PM
// Design Name: 
// Module Name: UART
// Project Name: 
// Target Devices: 
// Tool Versions: 
// Description: 
// 
// Dependencies: 
// 
// Revision:
// Revision 0.01 - File Created
// Additional Comments:
// 
//////////////////////////////////////////////////////////////////////////////////


module UART#(parameter DBITS=8, SB_TICK=16,FINAL_VALUE=175)(
    //Baud Gen Ports
    input clk, reset_n,
    //Reciever Ports
    input rx,
    output rx_done_tick,
    output [DBITS-1:0]rx_dout,
    //Transmitter Ports
    input [DBITS-1:0] tx_din,
    input tx_start,
    output tx,
    output tx_done_tick
    );
wire s_tick;

BaudRateGen #(.FINAL_VALUE(FINAL_VALUE)) DUT0(
.clk(clk),
.reset_n(reset_n),
.s_tick(s_tick)
);

UART_Receiver #(.DBITS(DBITS), .SB_TICK(SB_TICK)) DUT1(
.rx(rx),
.clk(clk),
.reset_n(reset_n),
.s_tick(s_tick),             
.rx_done_tick(rx_done_tick), 
.rx_dout(rx_dout)
   );

UART_Transmitter #(.DBITS(DBITS), .SB_TICK(SB_TICK)) DUT2(
.tx_din(tx_din),
.tx_start(tx_start),
.reset_n(reset_n),
.clk(clk),
.s_tick(s_tick),            
.tx(tx),
.tx_done_tick(tx_done_tick)
    );
endmodule

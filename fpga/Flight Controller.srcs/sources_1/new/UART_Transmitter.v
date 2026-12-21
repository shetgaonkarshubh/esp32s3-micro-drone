`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 11/06/2026 10:00:07 PM
// Design Name: 
// Module Name: UART_Transmitter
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


module UART_Transmitter
#(parameter DBITS=8, SB_TICK=16, PARITY_ENABLE=1)(
input s_tick,
input [DBITS-1:0] tx_din,
input tx_start,
input reset_n,clk,
output reg parityBitT,
output reg tx,
output reg tx_done_tick
    );
    
    reg [DBITS-1:0] b_reg, b_next;                      // to handle recieved bits
    reg [$clog2(DBITS)-1:0] n_reg, n_next;              // to keep track of the incoming bits  (no. of bits)
    reg [2:0] state_reg, state_next;                    // to handle the states
    reg [3:0] s_reg, s_next;                            // to handle the Baud Rate(16 per bit duraton)
    reg p_reg, p_next;
    
    localparam idle=0, start=1,
               data=2, stop=3,
               parity=4;
    
    
    always@(posedge clk, negedge reset_n)
    begin
    if(~reset_n)
    begin
    state_reg<=idle;
    b_reg<=0;
    n_reg<=0;
    s_reg<=0;
    p_reg<=0;
    end else
    begin
    state_reg<=state_next;
    b_reg<=b_next;
    n_reg<=n_next;
    s_reg<=s_next;
    p_reg<=p_next;
    end
    end
    
    always@(*)
    begin
    tx_done_tick=1'b0;
    tx=1'b1;
    state_next = state_reg;
    b_next = b_reg;
     n_next = n_reg;
     s_next = s_reg;
     p_next=p_reg;
     parityBitT=1'b0;
    case(state_reg)
    idle: begin
    tx='b1;
    if(tx_start==1)
    begin
    state_next=start;
    s_next=0;
    b_next=tx_din;
    p_next=^tx_din;
    end
    end
    start: begin
    tx=0;
    if(s_tick==1)
    begin
     if(s_reg==15)
     begin
     state_next=data;
     s_next=0;
     n_next=0; 
    end else begin
    s_next=s_reg+1;
    end
    end
    end
    data: begin
    tx=b_reg[0];
    if(s_tick==1)
    begin
    if(s_reg==15)
    begin
    s_next=0;
    b_next={b_reg>>1};
    if(n_reg==(DBITS-1))
    begin
    state_next=PARITY_ENABLE ? parity : stop;
    end
    else
    begin
    n_next=n_reg+1;
    end
    end
    else
    begin
    s_next=s_reg+1;
    end
    end
    end
    parity: begin
    tx=p_reg;
    if(s_tick==1)begin
     if(s_reg==15)begin
     state_next=stop;
     s_next=0;
     end else begin
     s_next=s_reg+1;
     end
    end
    parityBitT=p_reg;
    end
    stop: begin
    tx=1;
    if(s_tick==1)
    begin
    if(s_reg==(SB_TICK-1))
    begin
    tx_done_tick=1'b1;
    state_next = idle;
    end else 
    begin 
    s_next=s_reg+1;
    end
    end
    
    end
    endcase
    end
   
endmodule


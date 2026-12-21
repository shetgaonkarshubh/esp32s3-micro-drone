`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 10/20/2026 08:56:19 PM
// Design Name: 
// Module Name: Delayed_Debouncer_FSM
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


module Delayed_Debouncer_FSM(
input noise,timer_done,
input clk, reset_n,
output timer_reset,debounced
    );
    
    reg [1:0]state_reg, state_next;
    localparam s0=0;
    localparam s1=1;
    localparam s2=2;
    localparam s3=3;

always@(posedge clk, negedge reset_n)
begin
if(~reset_n)
state_reg<=s0;
else
state_reg<=state_next;
end

always@(*)
begin
state_next=state_reg;
case(state_reg)
s0:if(~noise)
state_next=s0;
else
state_next=s1;
s1:if(~noise)
state_next=s0;
else if(noise & ~timer_done)
state_next=s1;
else state_next=s2;
s2:if(noise)
state_next=s2;
else
state_next=s3;
s3:if(~noise&~timer_done)
state_next=s3;
else if(noise)
state_next=s2;
else if(~noise&timer_done)
state_next=s0;
default: state_next=s0;
endcase
end
assign timer_reset = (state_reg==s0 | state_reg==s2);
assign debounced = (state_reg==s2 | state_reg==s3);
endmodule

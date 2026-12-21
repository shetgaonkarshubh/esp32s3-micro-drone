`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 10/20/2026 09:56:57 PM
// Design Name: 
// Module Name: Edge_detector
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


module Edge_detector(
input level, clk, reset_n,
output p_edge,n_edge,_edge
    );
    
    reg state_reg, state_next;
    localparam s0=0,s1=1;
    
    always @(posedge clk, negedge reset_n)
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
   s0:if(~level)
   state_next=s0;
   else 
   state_next=s1;
   s1:if(level)
   state_next=s1;
   else
   state_next=s0;
   default: state_next=s0;
   endcase
    end
    assign p_edge = (state_reg==0) & (level==1);
    assign n_edge = (state_reg==1) & (level==0);
    assign _edge = p_edge|n_edge;
    
endmodule

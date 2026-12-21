`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 11/06/2026 11:30:22 PM
// Design Name: 
// Module Name: BaudRateGen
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


module BaudRateGen
#(parameter FINAL_VALUE=175)(
input clk, reset_n,
output reg s_tick
    );
    
    localparam BITS = (FINAL_VALUE > 0) ? $clog2(FINAL_VALUE + 1) : 1;
    reg [BITS-1:0] R_reg, R_next;
    
    always@(posedge clk, negedge reset_n)
    begin
    if(~reset_n)
    R_reg<=0;
    else
    R_reg<=R_next;
    end
    
    always@(*)begin
    if(R_reg==FINAL_VALUE)
    begin
    R_next=0;
    s_tick=1'b1;
    end
    else begin
    R_next=R_reg+1;
    s_tick=0;
    end
    
    end
endmodule

`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 10/18/2026 10:31:32 AM
// Design Name: 
// Module Name: BasicPWM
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


module BasicPWM
#(parameter R=8)(
input clk,
input reset_n,
input enable,
input [R:0]duty,
output pwm_out
    );
    
    reg [R-1:0]Q_reg, Q_next;
    always@(posedge clk, negedge reset_n)
    begin
    if(~reset_n)
    Q_reg<='b0;
    else if(enable)
    Q_reg<=Q_next;
    end
    always@(*)
    begin
    Q_next=Q_reg+1;
    end
    assign pwm_out = (Q_reg<duty);
endmodule



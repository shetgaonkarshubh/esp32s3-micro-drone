`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 10/17/2026 03:49:27 PM
// Design Name: 
// Module Name: Timer_Parameter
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


module Timer_Parameter
#(parameter FINAL_VALUE=255)(
input clk,
input reset_n,
input enable,
output done
    );
    localparam BITS = (FINAL_VALUE > 0) ? $clog2(FINAL_VALUE + 1) : 1;
    reg [BITS-1:0]Q_reg,Q_next;
    always@(posedge clk, negedge reset_n)
    begin
    if(~reset_n)
    Q_reg<=1'b0;
    else if (enable)
    Q_reg<=Q_next;
    else
    Q_reg<=Q_reg;
    end
    assign done = Q_reg == FINAL_VALUE;
   always@(*)
    begin
    Q_next=done?'b0:Q_reg+1;
    end

endmodule
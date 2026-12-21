`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 10/18/2026 11:52:14 AM
// Design Name: 
// Module Name: Steroid_PWM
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


module Steroid_PWM
#(parameter R=8, TIMER_BITS=15)(
input clk,
input reset_n,
input [R:0] duty,
input [TIMER_BITS-1:0] FINAL_VALUE,  //FINAL_VALUE is a waiting threshold
input enable,
output pwm_out,
output reg duty_error
    );
    reg [R:0]active_duty;
    wire tick;
    reg [R-1:0]Q_reg, Q_next;
    reg D_reg;
always@(posedge clk, negedge reset_n) begin
    if(~reset_n) begin
        Q_reg <= 'b0;
        active_duty <= 'b0;
        duty_error <= 1'b0;
        D_reg <= 1'b0;
    end else begin
        if(tick) begin
            Q_reg <= Q_next;

   if(Q_reg == 2**R-1) begin
       Q_reg <= 0;

       if(duty > 2**R) begin
           duty_error <= 1'b1;
           active_duty <= 0;
       end else begin
           duty_error <= 1'b0;
                    active_duty <= duty;
                end
            end
        end

        D_reg <= ~duty_error && enable && (Q_reg < active_duty);
    end
end
    always@(*)
    Q_next=Q_reg+1'b1;
    
    assign pwm_out=D_reg;
    timer_input #(.BITS(TIMER_BITS)) TI0(
    .clk(clk),
    .reset_n(reset_n),
    .enable(1'b1),
    .done(tick),
    .FINAL_VALUE(FINAL_VALUE)     
    );
endmodule


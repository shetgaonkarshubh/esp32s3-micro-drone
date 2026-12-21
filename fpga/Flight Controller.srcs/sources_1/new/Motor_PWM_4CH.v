`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 12/20/2026 12:55:30 PM
// Design Name: 
// Module Name: Motor_PWM_4CH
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


module Motor_PWM_4CH #(parameter R=8)(
input clk,
input reset_n,
input enable,
input [14:0]FINAL_VALUE,
input [R:0] duty_M1,duty_M2,duty_M3,duty_M4,
output [3:0] duty_error,
output pwm_M1,pwm_M2,pwm_M3,pwm_M4
    );
    
   Steroid_PWM #(.R(R)) DUT0(
.clk(clk),
.reset_n(reset_n),
.duty(duty_M1),
.FINAL_VALUE(FINAL_VALUE),
.enable(enable),
.pwm_out(pwm_M1),
.duty_error(duty_error[0])
);
   Steroid_PWM #(.R(R)) DUT1(
.clk(clk),
.reset_n(reset_n),
.duty(duty_M2),
.FINAL_VALUE(FINAL_VALUE),
.enable(enable),
.pwm_out(pwm_M2),
.duty_error(duty_error[1])
);
   Steroid_PWM #(.R(R)) DUT2(
.clk(clk),
.reset_n(reset_n),
.duty(duty_M3),
.FINAL_VALUE(FINAL_VALUE),
.enable(enable),
.pwm_out(pwm_M3),
.duty_error(duty_error[2])
);
   Steroid_PWM #(.R(R)) DUT3(
.clk(clk),
.reset_n(reset_n),
.duty(duty_M4),
.FINAL_VALUE(FINAL_VALUE),
.enable(enable),
.pwm_out(pwm_M4),
.duty_error(duty_error[3])
);

endmodule

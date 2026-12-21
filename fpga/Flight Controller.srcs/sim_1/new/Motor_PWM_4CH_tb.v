`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 12/20/2026 01:21:04 PM
// Design Name: 
// Module Name: Motor_PWM_4CH_tb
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


module Motor_PWM_4CH_tb();

reg clk;
reg reset_n;
reg enable;
reg [14:0]FINAL_VALUE;                 
reg [8:0] duty_M1,duty_M2,duty_M3,duty_M4;
wire [3:0] duty_error;                    
wire pwm_M1,pwm_M2,pwm_M3,pwm_M4;          
        
Motor_PWM_4CH DUT0(
.clk(clk),
.reset_n(reset_n),
.enable(enable),
.FINAL_VALUE(FINAL_VALUE),
.duty_M1(duty_M1),
.duty_M2(duty_M2),
.duty_M3(duty_M3),
.duty_M4(duty_M4),
.duty_error(duty_error),
.pwm_M1(pwm_M1),
.pwm_M2(pwm_M2),
.pwm_M3(pwm_M3),
.pwm_M4(pwm_M4)
);
        
always #5 clk=~clk;

task CHECKPWM;
input [8:0]duty_value_M1;
input [8:0]duty_value_M2;
input [8:0]duty_value_M3;
input [8:0]duty_value_M4;
integer i;
integer high_count_M1;
integer high_count_M2;
integer high_count_M3;
integer high_count_M4;
integer unknown_count;

@(negedge clk) 
begin
    @(negedge clk);
    duty_M1 = duty_value_M1;
    duty_M2 = duty_value_M2;
    duty_M3 = duty_value_M3;
    duty_M4 = duty_value_M4;

    repeat (257) @(negedge clk);
    
high_count_M1=0;
high_count_M2=0;
high_count_M3=0;
high_count_M4=0;
unknown_count=0;

for(i=0;i<256;i=i+1)begin
@(negedge clk)

if(pwm_M1===1'b1)
high_count_M1=high_count_M1+1'b1;
if(pwm_M2===1'b1)
high_count_M2=high_count_M2+1'b1;
if(pwm_M3===1'b1)
high_count_M3=high_count_M3+1'b1;
if(pwm_M4===1'b1)
high_count_M4=high_count_M4+1'b1;
 if ((^{pwm_M1, pwm_M2, pwm_M3, pwm_M4}) === 1'bx)
            unknown_count = unknown_count + 1;
    end

    if (high_count_M1 == duty_value_M1 &&
        high_count_M2 == duty_value_M2 &&
        high_count_M3 == duty_value_M3 &&
        high_count_M4 == duty_value_M4 &&
        unknown_count == 0 &&
        duty_error === 4'b0000)
        $display("PASS");
    else
        $display("FAIL: M1=%0d M2=%0d M3=%0d M4=%0d X/Z samples=%0d duty_error=%b",
                 high_count_M1, high_count_M2, high_count_M3, high_count_M4,
                 unknown_count, duty_error);
                 end
endtask

initial begin
clk=1'b0;
reset_n=1'b0;
duty_M1=9'b0;
duty_M2=9'b0;
duty_M3=9'b0;
duty_M4=9'b0;
FINAL_VALUE=15'b0;
enable=1'b0;

repeat (2) @(negedge clk);
reset_n = 1'b1;
enable = 1'b1;

CHECKPWM(9'd64, 9'd128, 9'd192, 9'd256);
$finish;
end

endmodule

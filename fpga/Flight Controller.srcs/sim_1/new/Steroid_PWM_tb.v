`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 12/19/2026 03:58:12 PM
// Design Name: 
// Module Name: Steroid_PWM_tb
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


module Steroid_PWM_tb();
reg clk;
reg reset_n;
reg [8:0] duty;
reg [14:0]FINAL_VALUE;
reg enable;
wire pwm_out;
wire duty_error;
integer errors;


Steroid_PWM DUT0(
.clk(clk),
.reset_n(reset_n),
.duty(duty),
.FINAL_VALUE(FINAL_VALUE),
.enable(enable),
.pwm_out(pwm_out),
.duty_error(duty_error)
);

//Clock
always #5 clk=~clk;

//Function
task Check_PWM;
input [8:0]duty_value;
integer i;
integer high_count;
integer unknown_count;

begin
@(negedge clk)
duty=duty_value;

repeat(256) @(negedge clk);

high_count=0;
unknown_count=0;

for(i=0;i<256;i=i+1) begin
    @(negedge clk);
    if(pwm_out===1'b1)
        high_count = high_count+1'b1;
    else if(pwm_out!==1'b0)
        unknown_count = unknown_count+1'b1;
end

if(high_count==duty_value && unknown_count==0)begin
$display("Passed Test, %0d is the High Count.", high_count);
end
else begin
$display("Failed Test, %0d is the High Count.", high_count);
errors=errors+1;
end
end
endtask


initial begin 
clk=1'b0;
reset_n=1'b0;
duty=9'b0;
FINAL_VALUE=15'b0;
enable=1'b0;
errors=1'b0;

repeat(2)   @(negedge clk);
reset_n=1'b1;
enable=1'b1;

    Check_PWM(9'd0);        // 0%
    Check_PWM(9'd64);       // 25%
    Check_PWM(9'd128);      // 50%
    Check_PWM(9'd192);      // 75%
    Check_PWM(9'd256);      // 100%

    if(errors == 0)
        $display("ALL TESTS PASSED");
    else
        $display("TOTAL FAILED TESTS = %0d", errors);

    $finish;
end

endmodule

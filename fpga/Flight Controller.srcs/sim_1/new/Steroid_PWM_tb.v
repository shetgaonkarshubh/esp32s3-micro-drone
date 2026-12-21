`timescale 1ns / 1ps

module Steroid_PWM_tb #(parameter STANDALONE = 1)(output reg done = 0);
    reg clk = 0;
    initial while (!done) #5 clk = ~clk;

    reg rst_n=0,enable=0;
    reg [4:0] duty=0;
    reg [14:0] terminal=2;
    wire pwm,error;
    integer count,i;
    Steroid_PWM #(.R(4)) dut(clk,rst_n,duty,terminal,enable,pwm,error);
    task check_pwm;
        input [4:0] command;
        input expected_error;
        input integer expected_high;
        begin
            duty=command;
            repeat(100) @(negedge clk);
            count=0;
            for(i=0;i<48;i=i+1) begin
                @(negedge clk);
                if (pwm===1) count=count+1;
                else if(pwm!==0) $fatal(1,"Steroid_PWM unknown");
            end
            if(error!==expected_error || count!=expected_high)
                $fatal(1,"Steroid_PWM duty %d high %d error %b",command,count,error);
        end
    endtask

    initial begin
        repeat(3) @(negedge clk); rst_n=1; enable=1;
        check_pwm(0,0,0); check_pwm(1,0,3); check_pwm(8,0,24);
        check_pwm(16,0,48); check_pwm(17,1,0); check_pwm(16,0,48);
        enable=0; @(negedge clk);
        if(pwm!==0) $fatal(1,"Steroid_PWM enable gate");
        $display("PASS: Steroid_PWM_tb");
        done = 1;
        if (STANDALONE) $finish;
    end

    initial begin
        #1000000;
        if (!done) $fatal(1, "Steroid_PWM_tb timed out");
    end
endmodule

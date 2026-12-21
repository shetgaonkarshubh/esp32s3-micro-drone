`timescale 1ns / 1ps

module Motor_PWM_4CH_tb #(parameter STANDALONE = 1)(output reg done = 0);
    reg clk = 0;
    initial while (!done) #5 clk = ~clk;

    reg rst_n=0,enable=0;
    reg [8:0] a=0,b=0,c=0,d=0;
    wire [3:0] error,pwm;
    integer counts[0:3]; integer i,j;
    Motor_PWM_4CH dut(clk,rst_n,enable,15'd0,a,b,c,d,error,pwm[0],pwm[1],pwm[2],pwm[3]);
    task check_channels;
        input integer ea,eb,ec,ed;
        input [3:0] errors;
        begin
            repeat(520) @(negedge clk);
            for(j=0;j<4;j=j+1) counts[j]=0;
            for(i=0;i<256;i=i+1) begin
                @(negedge clk);
                for(j=0;j<4;j=j+1) begin
                    if(pwm[j]===1'b1) counts[j]=counts[j]+1;
                    else if(pwm[j]!==1'b0) $fatal(1,"Motor PWM unknown channel %d",j);
                end
            end
            if(counts[0]!=ea || counts[1]!=eb || counts[2]!=ec || counts[3]!=ed || error!==errors)
                $fatal(1,"Motor PWM counts %d %d %d %d errors %b",counts[0],counts[1],counts[2],counts[3],error);
        end
    endtask

    initial begin
        repeat(3) @(negedge clk); rst_n=1; enable=1;
        a=64; b=128; c=192; d=256; check_channels(64,128,192,256,0);
        a=257; b=0; c=1; d=255; check_channels(0,0,1,255,4'b0001);
        enable=0; @(negedge clk); if(pwm!==0) $fatal(1,"Motor PWM enable gate");
        $display("PASS: Motor_PWM_4CH_tb");
        done = 1;
        if (STANDALONE) $finish;
    end

    initial begin
        #1000000;
        if (!done) $fatal(1, "Motor_PWM_4CH_tb timed out");
    end
endmodule

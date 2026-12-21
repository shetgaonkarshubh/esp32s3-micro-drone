`timescale 1ns / 1ps

module BasicPWM_tb #(parameter STANDALONE = 1)(output reg done = 0);
    reg clk = 0;
    initial while (!done) #5 clk = ~clk;

    reg rst_n = 0, enable = 0;
    reg [4:0] duty = 0;
    wire pwm;
    reg held_level;
    integer high_count, i;
    BasicPWM #(.R(4)) dut(clk, rst_n, enable, duty, pwm);
    task check_frame;
        input [4:0] command;
        begin
            @(negedge clk); duty = command;
            high_count = 0;
            for (i=0;i<16;i=i+1) begin
                @(negedge clk);
                if (pwm === 1'b1) high_count=high_count+1;
                else if (pwm !== 1'b0) $fatal(1,"BasicPWM unknown output");
            end
            if (high_count != command) $fatal(1,"BasicPWM duty %d expected %d",high_count,command);
        end
    endtask

    initial begin
        repeat(3) @(negedge clk); rst_n = 1; enable = 1;
        check_frame(0); check_frame(1); check_frame(8); check_frame(15); check_frame(16);
        check_frame(8);
        enable = 0; held_level = pwm;
        repeat(20) begin
            @(negedge clk);
            if(pwm !== held_level) $fatal(1,"BasicPWM enable must hold phase");
        end
        rst_n = 0; @(negedge clk);
        if(pwm !== 1) $fatal(1,"BasicPWM reset phase");
        $display("PASS: BasicPWM_tb");
        done = 1;
        if (STANDALONE) $finish;
    end

    initial begin
        #1000000;
        if (!done) $fatal(1, "BasicPWM_tb timed out");
    end
endmodule

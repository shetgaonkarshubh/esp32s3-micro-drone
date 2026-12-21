module BasicPWM_tb();

reg clk;
reg reset_n;
reg enable;
reg [8:0] duty;
wire pwm_out;

integer errors;

BasicPWM DUT0(
    .clk(clk),
    .reset_n(reset_n),
    .enable(enable),
    .duty(duty),
    .pwm_out(pwm_out)
);

// Clock generation
always #5 clk = ~clk;

// Self-checking task
task Check_PWM;
    input [8:0] duty_value;
    integer i;
    integer high_count;
    integer unknown_count;

    begin
        @(negedge clk);
        duty = duty_value;
        high_count = 0;
        unknown_count = 0;

        // Observe one complete PWM period
        for(i = 0; i < 256; i = i + 1) begin
            @(negedge clk);

            if(pwm_out === 1'b1)
                high_count = high_count + 1;
            else if(pwm_out !== 1'b0)
                unknown_count = unknown_count + 1;
        end

        // Compare actual and expected output
        if(high_count !== duty_value || unknown_count != 0) begin
            $display("FAIL | Expected = %0d | Actual = %0d | Unknown = %0d", duty_value, high_count, unknown_count);
            errors = errors + 1;
        end
        else begin
            $display("PASS | Expected = %0d | Actual = %0d", duty_value, high_count);
        end
    end
endtask

// Test stimulus
initial begin

    clk = 1'b0;
    reset_n = 1'b0;
    enable = 1'b0;
    duty = 9'd0;
    errors = 0;

    // Reset
    repeat(2) @(negedge clk);
    reset_n = 1'b1;
    enable = 1'b1;

    // Test different duty cycles
    Check_PWM(9'd0);        // 0%
    Check_PWM(9'd64);       // 25%
    Check_PWM(9'd128);      // 50%
    Check_PWM(9'd192);      // 75%
    Check_PWM(9'd256);      // 100%

    // Final result
    if(errors == 0)
        $display("ALL TESTS PASSED");
    else
        $display("TOTAL FAILED TESTS = %0d", errors);

    $finish;
end

endmodule
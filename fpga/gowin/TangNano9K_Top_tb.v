`timescale 1ns/1ps

module TangNano9K_Top_tb;
    reg clk=0, btn_rst_n=1, btn_kill_n=1, rx=1;
    wire tx;
    wire [3:0] pwm;
    wire [5:0] leds;

    always #18.5185 clk = ~clk;

    TangNano9K_Top dut (
        .clk_27m(clk), .btn_rst_n(btn_rst_n), .btn_kill_n(btn_kill_n),
        .esp_uart_rx(rx), .esp_uart_tx(tx), .motor_pwm(pwm), .leds_n(leds)
    );

    function [7:0] crc_byte;
        input [7:0] previous, value;
        reg [7:0] c;
        integer i;
        begin
            c = previous ^ value;
            for (i=0; i<8; i=i+1)
                c = c[7] ? ((c << 1) ^ 8'h07) : (c << 1);
            crc_byte = c;
        end
    endfunction

    task send_byte;
        input [7:0] b;
        integer i;
        begin
            rx=0; #8680.555;
            for (i=0; i<8; i=i+1) begin
                rx=b[i]; #8680.555;
            end
            rx=1; #8680.555;
        end
    endtask

    task send_packet;
        input [7:0] flags;
        input [15:0] duty;
        reg [7:0] crc;
        integer i;
        begin
            send_byte(8'haa); send_byte(8'h55);
            send_byte(flags); crc=crc_byte(0,flags);
            for (i=0; i<4; i=i+1) begin
                send_byte(duty[7:0]); crc=crc_byte(crc,duty[7:0]);
                send_byte(duty[15:8]); crc=crc_byte(crc,duty[15:8]);
            end
            send_byte(crc);
            repeat (20) @(negedge clk);
        end
    endtask

    initial begin
        // With no button press at power-up, reset must initially be active.
        #1;
        if (dut.controller_rst_n !== 0 || pwm !== 0)
            $fatal(1,"Power-on reset did not hold the motor outputs low");
        repeat (3) @(negedge clk);
        if (dut.controller_rst_n !== 0)
            $fatal(1,"Power-on reset released early");
        @(negedge clk);
        if (dut.controller_rst_n !== 1)
            $fatal(1,"Power-on reset did not release after four clocks");
        repeat (20) @(negedge clk);
        if (pwm !== 0 || dut.controller.armed !== 0 || dut.controller.wdt_timeout !== 1)
            $fatal(1,"Controller did not enter boot lock");

        send_packet(0,0);
        send_packet(1,0);
        send_packet(1,512);
        wait (pwm == 4'b1111);

        // Reset must clamp all motor outputs even while PWM is high.
        @(negedge clk); btn_rst_n=0; #1;
        if (pwm !== 0 || dut.controller_rst_n !== 0)
            $fatal(1,"Reset button did not immediately clamp all outputs");
        repeat (5) @(negedge clk);
        btn_rst_n=1;
        repeat (3) @(negedge clk);
        if (dut.controller_rst_n !== 0 || pwm !== 0)
            $fatal(1,"Reset released before synchronization");
        @(negedge clk);
        if (dut.controller_rst_n !== 1 || pwm !== 0)
            $fatal(1,"Reset release incorrect");
        repeat (20) @(negedge clk);
        if (dut.controller.armed !== 0 || dut.controller.wdt_timeout !== 1)
            $fatal(1,"Controller re-armed without a valid link");

        $display("PASS: TangNano9K_Top power-on and button reset integration");
        $finish;
    end

    initial begin
        #10000000;
        $fatal(1,"TangNano9K_Top_tb timed out");
    end
endmodule
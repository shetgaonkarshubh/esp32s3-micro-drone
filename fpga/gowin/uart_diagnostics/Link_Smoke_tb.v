`timescale 1ns / 1ps
module Link_Smoke_tb;
    reg clk=0, rx=1, rst_n=1;
    wire tx;
    wire [3:0] pwm;
    wire [5:0] led;
    integer wd_set_count=0, wd_clear_count=0, frames=0, before_recovery=0;
    reg [7:0] tele[0:5];
    reg [7:0] crc;
    integer i;
    always #18.5185 clk=~clk;
    TangNano9K_Top dut(.clk_27m(clk), .btn_rst_n(rst_n), .btn_kill_n(1'b1),
                       .esp_uart_rx(rx), .esp_uart_tx(tx), .motor_pwm(pwm), .leds_n(led));
    // Decode telemetry on the external TX pin, using UART's actual bit period.
    function [7:0] crc_byte;
        input [7:0] c, d;
        reg [7:0] v;
        integer j;
        begin
            v=c^d;
            for(j=0;j<8;j=j+1) v=v[7] ? (v<<1)^8'h07 : (v<<1);
            crc_byte=v;
        end
    endfunction
    task rx_byte;
        output [7:0] out;
        integer j;
        begin
            @(negedge tx); #13020.8325;
            for(j=0;j<8;j=j+1) begin
                out[j]=tx; #8680.555;
            end
            if(tx!==1'b1) $fatal(1,"TX stop bit invalid");
        end
    endtask
    task send_byte;
        input [7:0] val;
        integer j;
        begin
            rx=0; #8680.555;
            for(j=0;j<8;j=j+1) begin rx=val[j]; #8680.555; end
            rx=1; #8680.555;
        end
    endtask
    task send_zero_packet;
        integer j;
        begin
            send_byte(8'hAA); send_byte(8'h55);
            for(j=0;j<10;j=j+1) send_byte(8'h00);
        end
    endtask
    initial begin
        forever begin
            for(i=0;i<6;i=i+1) rx_byte(tele[i]);
            if(tele[0]!==8'h55 || tele[1]!==8'hAA) $fatal(1,"Telemetry sync invalid");
            crc=crc_byte(crc_byte(crc_byte(0,tele[2]),tele[3]),tele[4]);
            if(tele[5]!==crc) $fatal(1,"Telemetry CRC invalid");
            if(tele[2][1:0]===2'b10 || pwm!==0) $fatal(1,"Unexpected motor arming");
            if(tele[2][2]) wd_set_count=wd_set_count+1;
            else wd_clear_count=wd_clear_count+1;
            frames=frames+1;
            $display("telemetry seq=%0d watchdog=%0d status=%02h",tele[4],tele[2][2],tele[2]);
        end
    end
    initial begin
        // Wait for initial status, then send the exact temporary ESP32 packet.
        wait(wd_set_count>=1);
        send_zero_packet();
        wait(wd_clear_count>=1);
        wait(wd_set_count>=2);
        before_recovery=wd_clear_count;
        send_zero_packet();
        wait(wd_clear_count>before_recovery);
        if(pwm!==0 || frames<4) $fatal(1,"Link smoke test failed");
        $display("PASS: real UART pins, zero command, valid reply, watchdog timeout and recovery");
        $finish;
    end
    initial begin
        #160_000_000; $fatal(1,"Link smoke test timed out");
    end
endmodule

`timescale 1ns / 1ps

module Drone_Top_tb #(parameter STANDALONE = 1)(output reg done = 0);
    reg clk = 0;
    initial while (!done) #18.5185 clk = ~clk;

    reg rst_n=0,kill_n=1,rx=1;
    wire tx;
    wire [3:0] pwm;
    wire [5:0] led;
    Drone_Top #(.WDT_CYCLES(200000)) dut(
        .clk_27m(clk),.btn_rst_n(rst_n),.btn_kill_n(kill_n),
        .esp_uart_rx(rx),.esp_uart_tx(tx),.motor_pwm(pwm),.leds_n(led));

    function [7:0] crc_byte;
        input [7:0] previous, value;
        reg [7:0] c;
        integer i;
        begin
            c=previous^value;
            for(i=0;i<8;i=i+1) c=c[7] ? ((c<<1)^8'h07) : (c<<1);
            crc_byte=c;
        end
    endfunction

    task send_byte;
        input [7:0] b;
        integer i;
        begin
            rx=0; #8680.555;
            for(i=0;i<8;i=i+1) begin rx=b[i]; #8680.555; end
            rx=1; #8680.555;
        end
    endtask
    task send_packet;
        input [7:0] flags;
        input [15:0] d1,d2,d3,d4;
        input corrupt;
        reg [7:0] crc;
        begin
            send_byte(8'haa); send_byte(8'h55);
            send_byte(flags); crc=crc_byte(0,flags);
            send_byte(d1[7:0]); crc=crc_byte(crc,d1[7:0]);
            send_byte(d1[15:8]); crc=crc_byte(crc,d1[15:8]);
            send_byte(d2[7:0]); crc=crc_byte(crc,d2[7:0]);
            send_byte(d2[15:8]); crc=crc_byte(crc,d2[15:8]);
            send_byte(d3[7:0]); crc=crc_byte(crc,d3[7:0]);
            send_byte(d3[15:8]); crc=crc_byte(crc,d3[15:8]);
            send_byte(d4[7:0]); crc=crc_byte(crc,d4[7:0]);
            send_byte(d4[15:8]); crc=crc_byte(crc,d4[15:8]);
            send_byte(corrupt ? (crc^8'h01) : crc);
            repeat(20) @(negedge clk);
        end
    endtask
    task expect_safe;
        begin
            repeat(20) @(negedge clk);
            if(dut.armed!==0 || pwm!==4'b0000) $fatal(1,"Drone_Top unsafe disarmed output");
        end
    endtask
    integer i,j,counts[0:3];
    reg [7:0] telem[0:5];
    reg telemetry_ready=0;
    task read_byte;
        output reg [7:0] value;
        integer k;
        begin
            @(negedge tx); #13020.8325;
            for(k=0;k<8;k=k+1) begin value[k]=tx; #8680.555; end
            if(tx!==1) $fatal(1,"Drone_Top telemetry stop bit");
        end
    endtask
    integer t;
    initial begin
        wait(rst_n);
        for(t=0;t<6;t=t+1) read_byte(telem[t]);
        if(telem[0]!==8'h55 || telem[1]!==8'haa ||
           telem[5]!==crc_byte(crc_byte(crc_byte(0,telem[2]),telem[3]),telem[4]))
            $fatal(1,"Drone_Top telemetry frame CRC/header");
        telemetry_ready=1;
    end

    initial begin
        repeat(5) @(negedge clk); rst_n=1;
        expect_safe; if(dut.wdt_timeout!==1) $fatal(1,"Drone_Top watchdog reset");
        send_packet(1,0,0,0,0,0); expect_safe;
        send_packet(0,0,0,0,0,0);
        if(dut.arm_state!==2'b01) $fatal(1,"Drone_Top did not unlock");
        send_packet(1,10,0,0,0,0); expect_safe;
        send_packet(1,0,0,0,0,0);
        if(dut.armed!==1) $fatal(1,"Drone_Top arming");
        send_packet(1,256,512,768,1023,0);
        repeat(2048) @(negedge clk);
        for(j=0;j<4;j=j+1) counts[j]=0;
        for(i=0;i<1024;i=i+1) begin
            @(negedge clk);
            for(j=0;j<4;j=j+1) begin
                if(pwm[j]===1) counts[j]=counts[j]+1;
                else if(pwm[j]!==0) $fatal(1,"Drone_Top unknown motor PWM");
            end
        end
        if(counts[0]!=256 || counts[1]!=512 || counts[2]!=768 || counts[3]!=1023)
            $fatal(1,"Drone_Top motor counts %d %d %d %d",counts[0],counts[1],counts[2],counts[3]);
        send_packet(0,0,0,0,0,1);
        if(dut.armed!==1 || dut.m1_cmd!==256 || dut.rx_err_cnt!==1) $fatal(1,"Drone_Top CRC reject");
        repeat(200010) @(negedge clk);
        if(dut.wdt_timeout!==1) $fatal(1,"Drone_Top watchdog did not expire");
        expect_safe;
        send_packet(4,0,0,0,0,0);
        if(dut.arm_state!==2'b01) $fatal(1,"Drone_Top fault clear");
        send_packet(1,0,0,0,0,0);
        if(dut.armed!==1) $fatal(1,"Drone_Top re-arm");
        send_packet(2,0,0,0,0,0); expect_safe;
        if(dut.arm_state!==3) $fatal(1,"Drone_Top emergency stop");
        send_packet(4,0,0,0,0,0);
        send_packet(1,0,0,0,0,0);
        if(dut.armed!==1) $fatal(1,"Drone_Top re-arm after estop");
        kill_n=0; repeat(140000) @(negedge clk);
        if(dut.kill_sw!==1) $fatal(1,"Drone_Top physical kill not sampled");
        expect_safe;
        wait(telemetry_ready);
        $display("PASS: Drone_Top_tb");
        done = 1;
        if (STANDALONE) $finish;
    end

    initial begin
        #50000000;
        if (!done) $fatal(1, "Drone_Top_tb timed out");
    end
endmodule

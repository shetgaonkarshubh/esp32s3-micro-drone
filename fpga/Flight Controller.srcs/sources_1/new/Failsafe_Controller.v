`timescale 1ns / 1ps

module Failsafe_Controller #(
    parameter integer PWM_WIDTH = 10
) (
    input  wire                 clk,
    input  wire                 rst_n,

    input  wire                 armed,
    input  wire                 in_failsafe_state,
    input  wire                 wdt_timeout,
    input  wire                 kill_sw,
    input  wire                 estop_req,

    input  wire [PWM_WIDTH-1:0] m1_in,
    input  wire [PWM_WIDTH-1:0] m2_in,
    input  wire [PWM_WIDTH-1:0] m3_in,
    input  wire [PWM_WIDTH-1:0] m4_in,

    output reg  [PWM_WIDTH-1:0] m1_out,
    output reg  [PWM_WIDTH-1:0] m2_out,
    output reg  [PWM_WIDTH-1:0] m3_out,
    output reg  [PWM_WIDTH-1:0] m4_out,
    output reg                  pwm_en,
    output reg                  failsafe_active
);

    wire fault_now     = wdt_timeout || kill_sw || estop_req || in_failsafe_state;
    wire safe_to_drive = armed && !fault_now;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            m1_out          <= {PWM_WIDTH{1'b0}};
            m2_out          <= {PWM_WIDTH{1'b0}};
            m3_out          <= {PWM_WIDTH{1'b0}};
            m4_out          <= {PWM_WIDTH{1'b0}};
            pwm_en          <= 1'b0;
            failsafe_active <= 1'b0;
        end else begin
            failsafe_active <= fault_now;

            if (safe_to_drive) begin
                m1_out <= m1_in;
                m2_out <= m2_in;
                m3_out <= m3_in;
                m4_out <= m4_in;
                pwm_en <= 1'b1;
            end else begin
                // Brushed MOSFET safe state: 0% duty cycle (gate LOW)
                m1_out <= {PWM_WIDTH{1'b0}};
                m2_out <= {PWM_WIDTH{1'b0}};
                m3_out <= {PWM_WIDTH{1'b0}};
                m4_out <= {PWM_WIDTH{1'b0}};
                pwm_en <= 1'b0;
            end
        end
    end

endmodule

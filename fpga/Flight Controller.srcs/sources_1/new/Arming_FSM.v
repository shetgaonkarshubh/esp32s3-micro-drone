`timescale 1ns / 1ps

module Arming_FSM (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       pkt_valid,
    input  wire       arm_req,
    input  wire       estop_req,
    input  wire       clear_fault_req,
    input  wire       wdt_timeout,
    input  wire       kill_sw,           // Active-high debounced bench kill button
    input  wire       all_throttle_zero,
    output reg  [1:0] arm_state,
    output wire       armed,
    output wire       in_failsafe_state
);

    localparam [1:0] ST_BOOT_LOCK = 2'b00,
                     ST_DISARMED  = 2'b01,
                     ST_ARMED     = 2'b10,
                     ST_FAILSAFE  = 2'b11;

    reg link_ok;

    // Require at least one valid packet after boot or after a watchdog timeout
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            link_ok <= 1'b0;
        end else if (pkt_valid) begin
            link_ok <= 1'b1;
        end else if (wdt_timeout) begin
            link_ok <= 1'b0;
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            arm_state <= ST_BOOT_LOCK;
        end else begin
            case (arm_state)
                ST_BOOT_LOCK: begin
                    // Unlock only once ESP32 is communicating with arm OFF and throttle at 0
                    if (link_ok && !wdt_timeout && !kill_sw && !estop_req && !arm_req && all_throttle_zero)
                        arm_state <= ST_DISARMED;
                end

                ST_DISARMED: begin
                    if (kill_sw || estop_req)
                        arm_state <= ST_FAILSAFE;
                    else if (link_ok && !wdt_timeout && arm_req && all_throttle_zero)
                        arm_state <= ST_ARMED;
                end

                ST_ARMED: begin
                    if (wdt_timeout || kill_sw || estop_req)
                        arm_state <= ST_FAILSAFE;
                    else if (!arm_req)
                        arm_state <= ST_DISARMED;
                end

                ST_FAILSAFE: begin
                    // Sticky until link recovers, kill/estop cleared, arm OFF, throttle 0, and clear_fault set
                    if (link_ok && !wdt_timeout && !kill_sw && !estop_req && !arm_req && all_throttle_zero && clear_fault_req)
                        arm_state <= ST_DISARMED;
                end

                default: arm_state <= ST_FAILSAFE;
            endcase
        end
    end

    assign armed             = (arm_state == ST_ARMED);
    assign in_failsafe_state = (arm_state == ST_FAILSAFE);

endmodule

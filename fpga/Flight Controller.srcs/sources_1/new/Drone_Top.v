`timescale 1ns / 1ps

module Drone_Top #(
    parameter integer CLK_FREQ       = 27_000_000,
    parameter integer PWM_WIDTH      = 10,
    parameter integer MAX_DUTY       = 1023,       // 26.37 kHz @ 27 MHz
    parameter integer WDT_CYCLES     = 1_350_000,  // 50 ms @ 27 MHz
    parameter integer FIFO_SYNC_READ = 1, // Existing FIFO_Buffer uses synchronous reads
    parameter integer UART_BAUD      = 115_200
) (
    input  wire       clk_27m,      // Tang Nano 9K Pin 52
    input  wire       btn_rst_n,    // Tang Nano 9K Pin 4 (S2, active-low)
    input  wire       btn_kill_n,   // Tang Nano 9K Pin 3 (S1, active-low)

    // ESP32-S3 3.3V UART link
    input  wire       esp_uart_rx,  // From ESP32 TX
    output wire       esp_uart_tx,  // To ESP32 RX

    // 4-channel brushed MOSFET gate PWM outputs
    output wire [3:0] motor_pwm,

    // Tang Nano 9K active-low onboard LEDs (Pins 10, 11, 13, 14, 15, 16)
    output wire [5:0] leds_n
);

    wire rst_n = btn_rst_n;

    // -------------------------------------------------------------------------
    // Internal interconnects
    // -------------------------------------------------------------------------
    wire       kill_sw;

    wire [7:0] rx_fifo_dout;
    wire       rx_fifo_empty;
    wire       rx_fifo_rd_en;

    wire [7:0] tx_fifo_din;
    wire       tx_fifo_full;
    wire       tx_fifo_wr_en;

    wire                 arm_req;
    wire                 estop_req;
    wire                 clear_fault_req;
    wire [PWM_WIDTH-1:0] m1_cmd, m2_cmd, m3_cmd, m4_cmd;
    wire                 pkt_valid;
    wire                 crc_err;
    wire [7:0]           rx_err_cnt;

    wire                 wdt_timeout;

    wire [1:0]           arm_state;
    wire                 armed;
    wire                 in_failsafe_state;

    wire [PWM_WIDTH-1:0] m1_safe, m2_safe, m3_safe, m4_safe;
    wire                 pwm_en;
    wire                 failsafe_active;
    wire [3:0]           raw_motor_pwm;

    wire all_throttle_zero = (m1_cmd == {PWM_WIDTH{1'b0}}) &&
                             (m2_cmd == {PWM_WIDTH{1'b0}}) &&
                             (m3_cmd == {PWM_WIDTH{1'b0}}) &&
                             (m4_cmd == {PWM_WIDTH{1'b0}});

    // -------------------------------------------------------------------------
    // 1. Existing Module: Bench Kill Button Debouncer
    // Synchronizes and debounces the active-low physical kill button.
    // -------------------------------------------------------------------------
    Debouncer #(.CLK_FREQ(CLK_FREQ)) u_kill_debouncer (
        .clk     (clk_27m),
        .rst_n   (rst_n),
        .btn_in  (~btn_kill_n), // Convert active-low S1 to active-high kill
        .btn_out (kill_sw)
    );

    // -------------------------------------------------------------------------
    // 2. Existing Module: UART + TX/RX Synchronous FIFOs
    // 8N1 UART with a fractional sampling clock and synchronous FIFOs.
    // -------------------------------------------------------------------------
    UART_FIFO_Top #(.CLK_FREQ(CLK_FREQ), .UART_BAUD(UART_BAUD)) u_esp32_uart (
        .clk       (clk_27m),
        .rst_n     (rst_n),
        .rx        (esp_uart_rx),
        .tx        (esp_uart_tx),
        .rd_uart   (rx_fifo_rd_en),
        .r_data    (rx_fifo_dout),
        .rx_empty  (rx_fifo_empty),
        .wr_uart   (tx_fifo_wr_en),
        .w_data    (tx_fifo_din),
        .tx_full   (tx_fifo_full)
    );

    // -------------------------------------------------------------------------
    // 3. ESP32 RX Packet Parser + CRC-8 Validator
    // -------------------------------------------------------------------------
    ESP32_RX_Controller #(
        .CLK_FREQ        (CLK_FREQ),
        .BYTE_TIMEOUT_MS (5),
        .PWM_WIDTH       (PWM_WIDTH),
        .MAX_DUTY        (MAX_DUTY),
        .FIFO_SYNC_READ  (FIFO_SYNC_READ)
    ) u_esp32_rx (
        .clk             (clk_27m),
        .rst_n           (rst_n),
        .rx_fifo_dout    (rx_fifo_dout),
        .rx_fifo_empty   (rx_fifo_empty),
        .rx_fifo_rd_en   (rx_fifo_rd_en),
        .arm_req         (arm_req),
        .estop_req       (estop_req),
        .clear_fault_req (clear_fault_req),
        .m1_cmd          (m1_cmd),
        .m2_cmd          (m2_cmd),
        .m3_cmd          (m3_cmd),
        .m4_cmd          (m4_cmd),
        .pkt_valid       (pkt_valid),
        .crc_err         (crc_err),
        .rx_err_cnt      (rx_err_cnt)
    );

    // -------------------------------------------------------------------------
    // 4. Existing Module: 50 ms Hardware Watchdog Timer
    // Feed kick only from CRC-verified pkt_valid.
    // -------------------------------------------------------------------------
    Watchdog_Timer #(
        .TIMEOUT_CYCLES (WDT_CYCLES)
    ) u_wdt (
        .clk     (clk_27m),
        .rst_n   (rst_n),
        .kick    (pkt_valid),
        .timeout (wdt_timeout)
    );

    // -------------------------------------------------------------------------
    // 5. Arming State Machine
    // -------------------------------------------------------------------------
    Arming_FSM u_arm_fsm (
        .clk               (clk_27m),
        .rst_n             (rst_n),
        .pkt_valid         (pkt_valid),
        .arm_req           (arm_req),
        .estop_req         (estop_req),
        .clear_fault_req   (clear_fault_req),
        .wdt_timeout       (wdt_timeout),
        .kill_sw           (kill_sw),
        .all_throttle_zero (all_throttle_zero),
        .arm_state         (arm_state),
        .armed             (armed),
        .in_failsafe_state (in_failsafe_state)
    );

    // -------------------------------------------------------------------------
    // 6. Failsafe Output Gate
    // -------------------------------------------------------------------------
    Failsafe_Controller #(
        .PWM_WIDTH (PWM_WIDTH)
    ) u_failsafe (
        .clk               (clk_27m),
        .rst_n             (rst_n),
        .armed             (armed),
        .in_failsafe_state (in_failsafe_state),
        .wdt_timeout       (wdt_timeout),
        .kill_sw           (kill_sw),
        .estop_req         (estop_req),
        .m1_in             (m1_cmd),
        .m2_in             (m2_cmd),
        .m3_in             (m3_cmd),
        .m4_in             (m4_cmd),
        .m1_out            (m1_safe),
        .m2_out            (m2_safe),
        .m3_out            (m3_safe),
        .m4_out            (m4_safe),
        .pwm_en            (pwm_en),
        .failsafe_active   (failsafe_active)
    );

    // -------------------------------------------------------------------------
    // 7. Existing Module: 4-Channel Brushed Motor PWM
    // Existing four-channel driver, configured for PWM_WIDTH counter bits.
    // -------------------------------------------------------------------------
    Motor_PWM_4CH #(.R(PWM_WIDTH)) u_motor_pwm (
        .clk         (clk_27m),
        .reset_n     (rst_n && pwm_en),
        .enable      (pwm_en),
        .FINAL_VALUE (15'd0), // One PWM counter step per clock
        .duty_M1     ({1'b0, m1_safe}),
        .duty_M2     ({1'b0, m2_safe}),
        .duty_M3     ({1'b0, m3_safe}),
        .duty_M4     ({1'b0, m4_safe}),
        .duty_error  (),
        .pwm_M1      (raw_motor_pwm[0]),
        .pwm_M2      (raw_motor_pwm[1]),
        .pwm_M3      (raw_motor_pwm[2]),
        .pwm_M4      (raw_motor_pwm[3])
    );

    // Final hard output clamp so MOSFET gates stay LOW whenever disarmed/faulted
    assign motor_pwm = pwm_en ? raw_motor_pwm : 4'b0000;

    // -------------------------------------------------------------------------
    // 8. ESP32 TX Status Telemetry Controller (50 Hz)
    // -------------------------------------------------------------------------
    ESP32_TX_Controller #(
        .CLK_FREQ   (CLK_FREQ),
        .TX_RATE_HZ (50)
    ) u_esp32_tx (
        .clk             (clk_27m),
        .rst_n           (rst_n),
        .arm_state       (arm_state),
        .wdt_timeout     (wdt_timeout),
        .failsafe_active (failsafe_active),
        .kill_sw         (kill_sw),
        .crc_err_pulse   (crc_err),
        .rx_err_cnt      (rx_err_cnt),
        .tx_fifo_full    (tx_fifo_full),
        .tx_fifo_din     (tx_fifo_din),
        .tx_fifo_wr_en   (tx_fifo_wr_en)
    );

    // -------------------------------------------------------------------------
    // Onboard Active-Low LED Diagnostics
    //   LED[0]: ARMED
    //   LED[1]: FAILSAFE active
    //   LED[2]: Watchdog timeout
    //   LED[3]: RX packet heartbeat (blinks ~8 Hz at 1 kHz ESP32 packet rate)
    //   LED[4]: CRC error toggle
    //   LED[5]: Physical kill switch active
    // -------------------------------------------------------------------------
    reg [6:0] rx_hb_cnt;
    reg       crc_err_tog;

    always @(posedge clk_27m or negedge rst_n) begin
        if (!rst_n) begin
            rx_hb_cnt   <= 7'd0;
            crc_err_tog <= 1'b0;
        end else begin
            if (pkt_valid)
                rx_hb_cnt <= rx_hb_cnt + 7'd1;
            if (crc_err)
                crc_err_tog <= ~crc_err_tog;
        end
    end

    assign leds_n = ~{kill_sw, crc_err_tog, rx_hb_cnt[6], wdt_timeout, failsafe_active, armed};

endmodule

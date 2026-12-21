`timescale 1ns / 1ps

// Board integration for the Tang Nano 9K (GW1NR-9C).
module TangNano9K_Top (
    input  wire       clk_27m,
    input  wire       btn_rst_n,
    input  wire       btn_kill_n,
    input  wire       esp_uart_rx,
    output wire       esp_uart_tx,
    output wire [3:0] motor_pwm,
    output wire [5:0] leds_n
);
    // Gowin configuration initializes the register to zero. A reset-button
    // press asserts reset immediately; release is synchronized to the clock.
    (* ASYNC_REG = "TRUE" *) reg [3:0] reset_release = 4'b0000;

    always @(posedge clk_27m or negedge btn_rst_n) begin
        if (!btn_rst_n)
            reset_release <= 4'b0000;
        else
            reset_release <= {reset_release[2:0], 1'b1};
    end

    wire controller_rst_n = reset_release[3];
    wire [3:0] controller_pwm;

    Drone_Top #(
        .CLK_FREQ       (27_000_000),
        .PWM_WIDTH      (10),
        .MAX_DUTY       (1023),
        .WDT_CYCLES     (1_350_000),
        .FIFO_SYNC_READ (1),
        .UART_BAUD      (115_200)
    ) controller (
        .clk_27m      (clk_27m),
        .btn_rst_n    (controller_rst_n),
        .btn_kill_n   (btn_kill_n),
        .esp_uart_rx  (esp_uart_rx),
        .esp_uart_tx  (esp_uart_tx),
        .motor_pwm    (controller_pwm),
        .leds_n       (leds_n)
    );

    // Hold the external PWM pins low during board reset.
    assign motor_pwm = controller_rst_n ? controller_pwm : 4'b0000;
endmodule

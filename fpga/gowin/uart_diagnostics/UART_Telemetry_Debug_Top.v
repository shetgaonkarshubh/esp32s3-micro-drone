module UART_Telemetry_Debug_Top (
    input wire clk_27m,
    input wire btn_rst_n,
    input wire btn_kill_n,
    input wire esp_uart_rx,
    output wire esp_uart_tx,
    output wire [3:0] motor_pwm,
    output wire [5:0] leds_n,
    output wire usb_monitor_tx
);
    TangNano9K_Top controller (
        .clk_27m(clk_27m),
        .btn_rst_n(btn_rst_n),
        .btn_kill_n(btn_kill_n),
        .esp_uart_rx(esp_uart_rx),
        .esp_uart_tx(esp_uart_tx),
        .motor_pwm(),
        .leds_n(leds_n)
    );

    // The test contains the existing packet parser and telemetry transmitter.
    // Mirror external UART TX to the USB bridge while keeping motor outputs low.
    assign usb_monitor_tx = esp_uart_tx;
    assign motor_pwm = 4'b0000;
endmodule

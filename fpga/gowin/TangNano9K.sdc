# Master clock: 27 MHz oscillator, 37.037 ns period.
create_clock -name clk_27m -period 37.037 -waveform {0 18.5185} [get_ports {clk_27m}]

# The UART RX and button inputs are asynchronous to clk_27m. The RTL uses
# synchronizers for UART RX and kill, and synchronized reset release.
set_false_path -from [get_ports {esp_uart_rx}]
set_false_path -from [get_ports {btn_kill_n}]
set_false_path -from [get_ports {btn_rst_n}]

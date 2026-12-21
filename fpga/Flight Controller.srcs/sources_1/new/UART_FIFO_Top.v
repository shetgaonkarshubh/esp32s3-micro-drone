`timescale 1ns / 1ps

module UART_FIFO_Top #(
    parameter integer CLK_FREQ = 27_000_000,
    parameter integer UART_BAUD = 115_200,
    parameter integer FIFO_ADDR_WIDTH = 4
) (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       rx,
    output wire       tx,
    input  wire       rd_uart,
    output wire [7:0] r_data,
    output wire       rx_empty,
    input  wire       wr_uart,
    input  wire [7:0] w_data,
    output wire       tx_full
);

    // Fractional 16x sampling tick avoids rounding the 27 MHz baud divisor.
    localparam integer SAMPLE_RATE = UART_BAUD * 16;
    localparam integer ACC_BITS = $clog2(CLK_FREQ + SAMPLE_RATE);
    reg [ACC_BITS-1:0] phase;
    wire [ACC_BITS:0] phase_sum = {1'b0, phase} + SAMPLE_RATE;
    wire sample_tick = (phase_sum >= CLK_FREQ);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            phase <= 0;
        else if (sample_tick)
            phase <= phase_sum - CLK_FREQ;
        else
            phase <= phase_sum;
    end

    (* ASYNC_REG = "TRUE" *) reg [1:0] sync_rx;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            sync_rx <= 2'b11;
        else
            sync_rx <= {sync_rx[0], rx};
    end

    wire [7:0] rx_byte;
    wire rx_done;
    wire rx_full;
    UART_Receiver #(.PARITY_ENABLE(0)) u_rx (
        .rx(sync_rx[1]), .clk(clk), .reset_n(rst_n),
        .s_tick(sample_tick), .rx_done_tick(rx_done), .rx_dout(rx_byte),
        .parityBitR(), .ParityError()
    );

    FIFO_Buffer #(.ADDR_WIDTH(FIFO_ADDR_WIDTH)) u_rx_fifo (
        .clk(clk), .reset_n(rst_n),
        .rd_en(rd_uart), .wr_en(rx_done && !rx_full),
        .full(rx_full), .empty(rx_empty),
        .d_in(rx_byte), .d_out(r_data)
    );

    wire [7:0] tx_byte;
    wire tx_empty;
    wire tx_done;

    localparam [1:0] TX_IDLE = 2'd0, TX_START = 2'd1, TX_BUSY = 2'd2;
    reg [1:0] tx_state;
    wire tx_fifo_rd = (tx_state == TX_IDLE) && !tx_empty;
    wire tx_start = (tx_state == TX_START);

    FIFO_Buffer #(.ADDR_WIDTH(FIFO_ADDR_WIDTH)) u_tx_fifo (
        .clk(clk), .reset_n(rst_n),
        .rd_en(tx_fifo_rd), .wr_en(wr_uart),
        .full(tx_full), .empty(tx_empty),
        .d_in(w_data), .d_out(tx_byte)
    );

    // FIFO read data is registered; launch the UART on the following clock.
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            tx_state <= TX_IDLE;
        else begin
            case (tx_state)
                TX_IDLE:  if (!tx_empty) tx_state <= TX_START;
                TX_START: tx_state <= TX_BUSY;
                TX_BUSY:  if (tx_done) tx_state <= TX_IDLE;
                default: tx_state <= TX_IDLE;
            endcase
        end
    end

    UART_Transmitter #(.PARITY_ENABLE(0)) u_tx (
        .s_tick(sample_tick), .tx_din(tx_byte), .tx_start(tx_start),
        .reset_n(rst_n), .clk(clk),
        .parityBitT(), .tx(tx), .tx_done_tick(tx_done)
    );
endmodule

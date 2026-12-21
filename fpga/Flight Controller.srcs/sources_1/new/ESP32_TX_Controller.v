`timescale 1ns / 1ps

module ESP32_TX_Controller #(
    parameter integer CLK_FREQ   = 27_000_000,
    parameter integer TX_RATE_HZ = 50
) (
    input  wire       clk,
    input  wire       rst_n,

    // Telemetry inputs
    input  wire [1:0] arm_state,
    input  wire       wdt_timeout,
    input  wire       failsafe_active,
    input  wire       kill_sw,
    input  wire       crc_err_pulse,
    input  wire [7:0] rx_err_cnt,

    // TX FIFO interface
    input  wire       tx_fifo_full,
    output reg  [7:0] tx_fifo_din,
    output reg        tx_fifo_wr_en
);

    localparam [23:0] TX_PERIOD = CLK_FREQ / TX_RATE_HZ;

    localparam [2:0] ST_IDLE = 3'd0,
                     ST_B0   = 3'd1, // 0x55
                     ST_B1   = 3'd2, // 0xAA
                     ST_B2   = 3'd3, // status_byte
                     ST_B3   = 3'd4, // rx_err_cnt
                     ST_B4   = 3'd5, // pkt_seq
                     ST_B5   = 3'd6; // crc8

    reg [2:0]  state;
    reg        wait_gap;        // 1-cycle gap for FIFO full flag & CRC settle
    reg [23:0] tx_timer;
    reg [7:0]  pkt_seq;
    reg        crc_err_latched; // Sticky between telemetry frames

    reg [7:0]  status_lat;
    reg [7:0]  err_lat;
    reg [7:0]  seq_lat;

    reg        crc_init;
    reg        crc_en;
    reg [7:0]  crc_data;
    wire [7:0] crc_val;

    CRC_Checker u_tx_crc (
        .clk      (clk),
        .rst_n    (rst_n),
        .crc_init (crc_init),
        .crc_en   (crc_en),
        .data_in  (crc_data),
        .crc_out  (crc_val)
    );

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state           <= ST_IDLE;
            wait_gap        <= 1'b0;
            tx_timer        <= 24'd0;
            pkt_seq         <= 8'd0;
            crc_err_latched <= 1'b0;
            status_lat      <= 8'd0;
            err_lat         <= 8'd0;
            seq_lat         <= 8'd0;
            crc_init        <= 1'b0;
            crc_en          <= 1'b0;
            crc_data        <= 8'd0;
            tx_fifo_din     <= 8'd0;
            tx_fifo_wr_en   <= 1'b0;
        end else begin
            // Default 1-cycle pulses
            tx_fifo_wr_en <= 1'b0;
            crc_init      <= 1'b0;
            crc_en        <= 1'b0;

            if (crc_err_pulse)
                crc_err_latched <= 1'b1;

            // Periodic rate timer
            if (tx_timer >= TX_PERIOD - 24'd1)
                tx_timer <= 24'd0;
            else
                tx_timer <= tx_timer + 24'd1;

            if (wait_gap) begin
                wait_gap <= 1'b0;
            end else begin
                case (state)
                    ST_IDLE: begin
                        if (tx_timer == TX_PERIOD - 24'd1) begin
                            status_lat      <= {2'b00, crc_err_latched, kill_sw, failsafe_active, wdt_timeout, arm_state};
                            err_lat         <= rx_err_cnt;
                            seq_lat         <= pkt_seq;
                            pkt_seq         <= pkt_seq + 8'd1;
                            crc_err_latched <= 1'b0;
                            crc_init        <= 1'b1;
                            wait_gap        <= 1'b1;
                            state           <= ST_B0;
                        end
                    end

                    ST_B0: if (!tx_fifo_full) begin
                        tx_fifo_din   <= 8'h55;
                        tx_fifo_wr_en <= 1'b1;
                        wait_gap      <= 1'b1;
                        state         <= ST_B1;
                    end

                    ST_B1: if (!tx_fifo_full) begin
                        tx_fifo_din   <= 8'hAA;
                        tx_fifo_wr_en <= 1'b1;
                        wait_gap      <= 1'b1;
                        state         <= ST_B2;
                    end

                    ST_B2: if (!tx_fifo_full) begin
                        tx_fifo_din   <= status_lat;
                        tx_fifo_wr_en <= 1'b1;
                        crc_data      <= status_lat;
                        crc_en        <= 1'b1;
                        wait_gap      <= 1'b1;
                        state         <= ST_B3;
                    end

                    ST_B3: if (!tx_fifo_full) begin
                        tx_fifo_din   <= err_lat;
                        tx_fifo_wr_en <= 1'b1;
                        crc_data      <= err_lat;
                        crc_en        <= 1'b1;
                        wait_gap      <= 1'b1;
                        state         <= ST_B4;
                    end

                    ST_B4: if (!tx_fifo_full) begin
                        tx_fifo_din   <= seq_lat;
                        tx_fifo_wr_en <= 1'b1;
                        crc_data      <= seq_lat;
                        crc_en        <= 1'b1;
                        wait_gap      <= 1'b1;
                        state         <= ST_B5;
                    end

                    ST_B5: if (!tx_fifo_full) begin
                        tx_fifo_din   <= crc_val;
                        tx_fifo_wr_en <= 1'b1;
                        wait_gap      <= 1'b1;
                        state         <= ST_IDLE;
                    end

                    default: state <= ST_IDLE;
                endcase
            end
        end
    end

endmodule

`timescale 1ns / 1ps

module ESP32_RX_Controller #(
    parameter integer CLK_FREQ        = 27_000_000,
    parameter integer BYTE_TIMEOUT_MS = 5,
    parameter integer PWM_WIDTH       = 10,
    parameter integer MAX_DUTY        = 1023,
    parameter integer FIFO_SYNC_READ  = 1
) (
    input  wire                 clk,
    input  wire                 rst_n,

    // RX FIFO interface
    input  wire [7:0]           rx_fifo_dout,
    input  wire                 rx_fifo_empty,
    output wire                 rx_fifo_rd_en,

    // Decoded commands (updated atomically on valid CRC)
    output reg                  arm_req,
    output reg                  estop_req,
    output reg                  clear_fault_req,
    output reg  [PWM_WIDTH-1:0] m1_cmd,
    output reg  [PWM_WIDTH-1:0] m2_cmd,
    output reg  [PWM_WIDTH-1:0] m3_cmd,
    output reg  [PWM_WIDTH-1:0] m4_cmd,

    // Status pulses & counters
    output reg                  pkt_valid,   // 1-cycle pulse -> feeds Watchdog_Timer
    output reg                  crc_err,     // 1-cycle pulse on bad CRC
    output reg  [7:0]           rx_err_cnt
);

    localparam [23:0] TIMEOUT_CYCLES = (CLK_FREQ / 1000) * BYTE_TIMEOUT_MS;
    localparam [15:0] MAX_DUTY_16    = MAX_DUTY;
    localparam [PWM_WIDTH-1:0] MAX_DUTY_VEC = MAX_DUTY;

    // Parser FSM states
    localparam [1:0] ST_SYNC1   = 2'd0,
                     ST_SYNC2   = 2'd1,
                     ST_PAYLOAD = 2'd2,
                     ST_CRC     = 2'd3;

    // FIFO read-latency states (used when FIFO_SYNC_READ = 1)
    localparam FETCH_IDLE   = 1'b0,
               FETCH_SAMPLE = 1'b1;

    reg [1:0]  parse_state;
    reg        fetch_state;
    reg [3:0]  byte_idx;
    reg [23:0] timeout_cnt;

    // Staging buffers (never exposed to motors until CRC passes)
    reg [7:0]  cmd_flags_buf;
    reg [15:0] m1_buf, m2_buf, m3_buf, m4_buf;

    // CRC engine signals
    reg        crc_init;
    reg        crc_en;
    reg [7:0]  crc_data;
    wire [7:0] crc_val;

    CRC_Checker u_rx_crc (
        .clk      (clk),
        .rst_n    (rst_n),
        .crc_init (crc_init),
        .crc_en   (crc_en),
        .data_in  (crc_data),
        .crc_out  (crc_val)
    );

    // Clamp 16-bit packet throttle value to MAX_DUTY
    function [PWM_WIDTH-1:0] clamp_duty;
        input [15:0] val;
        begin
            if (val > MAX_DUTY_16)
                clamp_duty = MAX_DUTY_VEC;
            else
                clamp_duty = val[PWM_WIDTH-1:0];
        end
    endfunction

    // Gate FIFO reads while CRC updates (1 cycle) so crc_val is settled before ST_CRC
    wire byte_ready;
    generate
        if (FIFO_SYNC_READ != 0) begin : gen_sync_rd
            assign rx_fifo_rd_en = (fetch_state == FETCH_IDLE) && !rx_fifo_empty && !crc_init && !crc_en;
            assign byte_ready    = (fetch_state == FETCH_SAMPLE);
        end else begin : gen_fwft_rd
            assign rx_fifo_rd_en = !rx_fifo_empty && !crc_init && !crc_en;
            assign byte_ready    = rx_fifo_rd_en;
        end
    endgenerate

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            parse_state     <= ST_SYNC1;
            fetch_state     <= FETCH_IDLE;
            byte_idx        <= 4'd0;
            timeout_cnt     <= 24'd0;
            cmd_flags_buf   <= 8'd0;
            m1_buf          <= 16'd0;
            m2_buf          <= 16'd0;
            m3_buf          <= 16'd0;
            m4_buf          <= 16'd0;
            crc_init        <= 1'b0;
            crc_en          <= 1'b0;
            crc_data        <= 8'd0;
            arm_req         <= 1'b0;
            estop_req       <= 1'b0;
            clear_fault_req <= 1'b0;
            m1_cmd          <= {PWM_WIDTH{1'b0}};
            m2_cmd          <= {PWM_WIDTH{1'b0}};
            m3_cmd          <= {PWM_WIDTH{1'b0}};
            m4_cmd          <= {PWM_WIDTH{1'b0}};
            pkt_valid       <= 1'b0;
            crc_err         <= 1'b0;
            rx_err_cnt      <= 8'd0;
        end else begin
            // Default 1-cycle pulses
            crc_init  <= 1'b0;
            crc_en    <= 1'b0;
            pkt_valid <= 1'b0;
            crc_err   <= 1'b0;

            // Advance 1-cycle synchronous FIFO fetch state
            if (FIFO_SYNC_READ != 0) begin
                if (fetch_state == FETCH_IDLE) begin
                    if (rx_fifo_rd_en)
                        fetch_state <= FETCH_SAMPLE;
                end else begin
                    fetch_state <= FETCH_IDLE;
                end
            end

            // Inter-byte timeout resets stuck mid-packet transfers
            if (parse_state != ST_SYNC1 && !byte_ready) begin
                if (timeout_cnt >= TIMEOUT_CYCLES - 24'd1) begin
                    parse_state <= ST_SYNC1;
                    timeout_cnt <= 24'd0;
                    rx_err_cnt  <= rx_err_cnt + 8'd1;
                end else begin
                    timeout_cnt <= timeout_cnt + 24'd1;
                end
            end else begin
                timeout_cnt <= 24'd0;
            end

            // Process incoming byte
            if (byte_ready) begin
                case (parse_state)
                    ST_SYNC1: begin
                        if (rx_fifo_dout == 8'hAA)
                            parse_state <= ST_SYNC2;
                    end

                    ST_SYNC2: begin
                        if (rx_fifo_dout == 8'h55) begin
                            parse_state <= ST_PAYLOAD;
                            byte_idx    <= 4'd0;
                            crc_init    <= 1'b1;
                        end else if (rx_fifo_dout == 8'hAA) begin
                            parse_state <= ST_SYNC2; // Stay ready for 0xAA 0xAA 0x55
                        end else begin
                            parse_state <= ST_SYNC1;
                        end
                    end

                    ST_PAYLOAD: begin
                        crc_data <= rx_fifo_dout;
                        crc_en   <= 1'b1;

                        case (byte_idx)
                            4'd0: cmd_flags_buf <= rx_fifo_dout;
                            4'd1: m1_buf[7:0]   <= rx_fifo_dout;
                            4'd2: m1_buf[15:8]  <= rx_fifo_dout;
                            4'd3: m2_buf[7:0]   <= rx_fifo_dout;
                            4'd4: m2_buf[15:8]  <= rx_fifo_dout;
                            4'd5: m3_buf[7:0]   <= rx_fifo_dout;
                            4'd6: m3_buf[15:8]  <= rx_fifo_dout;
                            4'd7: m4_buf[7:0]   <= rx_fifo_dout;
                            4'd8: m4_buf[15:8]  <= rx_fifo_dout;
                            default: ;
                        endcase

                        if (byte_idx == 4'd8) begin
                            parse_state <= ST_CRC;
                        end else begin
                            byte_idx <= byte_idx + 4'd1;
                        end
                    end

                    ST_CRC: begin
                        if (rx_fifo_dout == crc_val) begin
                            arm_req         <= cmd_flags_buf[0];
                            estop_req       <= cmd_flags_buf[1];
                            clear_fault_req <= cmd_flags_buf[2];
                            m1_cmd          <= clamp_duty(m1_buf);
                            m2_cmd          <= clamp_duty(m2_buf);
                            m3_cmd          <= clamp_duty(m3_buf);
                            m4_cmd          <= clamp_duty(m4_buf);
                            pkt_valid       <= 1'b1;
                        end else begin
                            crc_err    <= 1'b1;
                            rx_err_cnt <= rx_err_cnt + 8'd1;
                        end
                        parse_state <= ST_SYNC1;
                    end

                    default: parse_state <= ST_SYNC1;
                endcase
            end
        end
    end

endmodule

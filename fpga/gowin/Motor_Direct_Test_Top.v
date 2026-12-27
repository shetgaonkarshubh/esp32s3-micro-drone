`timescale 1ns / 1ps

// Direct FPGA bench test: spins M1 (pin 27) -> M2 (pin 28) -> M3 (pin 29) -> M4 (pin 30)
// in order for 2s each at 20% duty (205/1024), then stops. Press S2 to replay, S1 to abort.
module Motor_Direct_Test_Top (
    input  wire       clk_27m,
    input  wire       btn_rst_n,
    input  wire       btn_kill_n,
    input  wire       esp_uart_rx,
    output wire       esp_uart_tx,
    output wire [3:0] motor_pwm,
    output reg  [5:0] leds_n
);
    localparam [28:0] TEN_SEC_CYCLES  = 29'd270_000_000;
    localparam [10:0] DUTY_100PCT     = 11'd1024;

    localparam [2:0] S_M1   = 3'd0;
    localparam [2:0] S_M2   = 3'd1;
    localparam [2:0] S_M3   = 3'd2;
    localparam [2:0] S_M4   = 3'd3;
    localparam [2:0] S_DONE = 3'd4;

    (* ASYNC_REG = "TRUE" *) reg [3:0] reset_release = 4'b0000;
    always @(posedge clk_27m or negedge btn_rst_n) begin
        if (!btn_rst_n)
            reset_release <= 4'b0000;
        else
            reset_release <= {reset_release[2:0], 1'b1};
    end
    wire rst_n = reset_release[3];

    reg [2:0]  state   = S_M1;
    reg [28:0] timer   = 29'd0;
    reg [9:0]  pwm_cnt = 10'd0;

    always @(posedge clk_27m or negedge rst_n) begin
        if (!rst_n) begin
            state   <= S_M1;
            timer   <= 29'd0;
            pwm_cnt <= 10'd0;
        end else begin
            pwm_cnt <= pwm_cnt + 10'd1;
            if (!btn_kill_n) begin
                state <= S_DONE;
                timer <= 29'd0;
            end else if (state != S_DONE) begin
                if (timer >= TEN_SEC_CYCLES - 29'd1) begin
                    timer <= 29'd0;
                    state <= S_DONE;
                end else begin
                    timer <= timer + 29'd1;
                end
            end
        end
    end

    wire pwm_active = rst_n && btn_kill_n && (state != S_DONE) && ({1'b0, pwm_cnt} < DUTY_100PCT);

    assign motor_pwm    = {4{pwm_active}};
    assign esp_uart_tx  = 1'b1;

    always @(*) begin
        leds_n = (state != S_DONE) ? 6'b110000 : 6'b111111;
    end
endmodule

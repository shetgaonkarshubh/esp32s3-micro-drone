`timescale 1ns / 1ps

module All_Tests_tb;
    wire [20:0] done;
    BasicPWM_tb #(.STANDALONE(0)) test_0(.done(done[0]));
    timer_input_tb #(.STANDALONE(0)) test_1(.done(done[1]));
    Timer_Parameter_tb #(.STANDALONE(0)) test_2(.done(done[2]));
    BaudRateGen_tb #(.STANDALONE(0)) test_3(.done(done[3]));
    Edge_detector_tb #(.STANDALONE(0)) test_4(.done(done[4]));
    Delayed_Debouncer_FSM_tb #(.STANDALONE(0)) test_5(.done(done[5]));
    Debouncer_tb #(.STANDALONE(0)) test_6(.done(done[6]));
    CRC_Checker_tb #(.STANDALONE(0)) test_7(.done(done[7]));
    Watchdog_Timer_tb #(.STANDALONE(0)) test_8(.done(done[8]));
    FIFO_Buffer_tb #(.STANDALONE(0)) test_9(.done(done[9]));
    Steroid_PWM_tb #(.STANDALONE(0)) test_10(.done(done[10]));
    Motor_PWM_4CH_tb #(.STANDALONE(0)) test_11(.done(done[11]));
    Arming_FSM_tb #(.STANDALONE(0)) test_12(.done(done[12]));
    Failsafe_Controller_tb #(.STANDALONE(0)) test_13(.done(done[13]));
    UART_Receiver_tb #(.STANDALONE(0)) test_14(.done(done[14]));
    UART_Transmitter_tb #(.STANDALONE(0)) test_15(.done(done[15]));
    UART_tb #(.STANDALONE(0)) test_16(.done(done[16]));
    UART_FIFO_Top_tb #(.STANDALONE(0)) test_17(.done(done[17]));
    ESP32_RX_Controller_tb #(.STANDALONE(0)) test_18(.done(done[18]));
    ESP32_TX_Controller_tb #(.STANDALONE(0)) test_19(.done(done[19]));
    Drone_Top_tb #(.STANDALONE(0)) test_20(.done(done[20]));
    initial begin
        wait (&done);
        $display("ALL 21 FLIGHT CONTROLLER TESTBENCHES PASSED");
        $finish;
    end
    initial begin
        #60000000;
        $fatal(1, "Full regression timed out: completion bitmap %b", done);
    end
endmodule

idf_component_register(
    SRCS "main.c" "i2c_scan.c" "i2c_register_probe.c" "imu_samples.c" "motor1.c"
         "../../uart_link_test/src/fpga_protocol.c" "../../../hardware/imu/src/mpu6050.c"
    INCLUDE_DIRS "." "../../uart_link_test/src" "../../../hardware/imu/src"
    REQUIRES driver esp_driver_uart esp_timer
)

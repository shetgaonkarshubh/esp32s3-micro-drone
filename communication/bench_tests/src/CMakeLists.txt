idf_component_register(
    SRCS "main.c" "i2c_scan.c" "i2c_register_probe.c" "imu_samples.c" "motor1.c" "motor27_wifi.c"
         "../../src/wifi_udp.c" "../../uart_link_test/src/fpga_protocol.c" "../../../hardware/imu/src/mpu6050.c"
    INCLUDE_DIRS "." "../../src" "../../uart_link_test/src" "../../../hardware/imu/src"
    REQUIRES driver esp_driver_uart esp_timer esp_wifi esp_event esp_netif nvs_flash
)

idf_component_register(
    SRCS "main.c" "wifi_udp.c" "flight_control.c"
         "../../pid/madgwick.c"
         "../../hardware/imu/src/mpu6050.c" "../uart_link_test/src/fpga_protocol.c"
    INCLUDE_DIRS "." "../../pid" "../../hardware/imu/src" "../uart_link_test/src"
    REQUIRES driver esp_driver_ledc esp_driver_uart esp_timer esp_wifi esp_event esp_netif
             nvs_flash esp_psram spi_flash esp_hw_support
)

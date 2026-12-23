#include <stdio.h>
#include "driver/i2c.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static void probe(int sda, int scl, int hz)
{
    gpio_reset_pin(sda);
    gpio_reset_pin(scl);
    gpio_set_direction(sda, GPIO_MODE_INPUT);
    gpio_set_direction(scl, GPIO_MODE_INPUT);
    gpio_set_pull_mode(sda, GPIO_PULLUP_ONLY);
    gpio_set_pull_mode(scl, GPIO_PULLUP_ONLY);
    vTaskDelay(pdMS_TO_TICKS(20));
    printf("Probe SDA=%d SCL=%d speed=%d idle=%d,%d\n",
           sda, scl, hz, gpio_get_level(sda), gpio_get_level(scl));
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER, .sda_io_num = sda, .scl_io_num = scl,
        .sda_pullup_en = GPIO_PULLUP_ENABLE, .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = hz,
    };
    if (i2c_param_config(I2C_NUM_0, &conf) != ESP_OK ||
        i2c_driver_install(I2C_NUM_0, I2C_MODE_MASTER, 0, 0, 0) != ESP_OK) {
        printf("Driver initialization failed\n");
        return;
    }
    int found = 0;
    for (int address = 0x08; address < 0x78; ++address) {
        i2c_cmd_handle_t cmd = i2c_cmd_link_create();
        i2c_master_start(cmd);
        i2c_master_write_byte(cmd, (address << 1), true);
        i2c_master_stop(cmd);
        esp_err_t err = i2c_master_cmd_begin(I2C_NUM_0, cmd, pdMS_TO_TICKS(10));
        i2c_cmd_link_delete(cmd);
        if (err == ESP_OK) {
            uint8_t reg = 0x75, id = 0;
            err = i2c_master_write_read_device(I2C_NUM_0, address, &reg, 1,
                                                &id, 1, pdMS_TO_TICKS(10));
            printf("ACK address=0x%02X WHO_AM_I=0x%02X result=%s\n",
                   address, id, esp_err_to_name(err));
            ++found;
        }
    }
    printf("Found %d device(s)\n", found);
    i2c_driver_delete(I2C_NUM_0);
    gpio_reset_pin(sda);
    gpio_reset_pin(scl);
}

void run_i2c_scan(void)
{
    while (true) {
        probe(9, 8, 100000);
        probe(8, 9, 100000);
        probe(9, 8, 400000);
        probe(8, 9, 400000);
        vTaskDelay(pdMS_TO_TICKS(3000));
    }
}

#include <stdio.h>
#include "driver/i2c.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static void check(int hz)
{
    i2c_config_t cfg = {
        .mode=I2C_MODE_MASTER, .sda_io_num=9, .scl_io_num=8,
        .sda_pullup_en=GPIO_PULLUP_ENABLE, .scl_pullup_en=GPIO_PULLUP_ENABLE,
        .master.clk_speed=hz,
    };
    ESP_ERROR_CHECK(i2c_param_config(I2C_NUM_0, &cfg));
    ESP_ERROR_CHECK(i2c_driver_install(I2C_NUM_0, I2C_MODE_MASTER, 0, 0, 0));
    printf("TEST frequency %d\n", hz);
    for (int attempt=0; attempt<3; ++attempt) {
        for (uint8_t address=0x68; address<=0x69; ++address) {
            uint8_t reg=0x75, id=0xFF;
            esp_err_t err=i2c_master_write_read_device(I2C_NUM_0,address,&reg,1,&id,1,pdMS_TO_TICKS(20));
            printf("Address %02x id=%02x %s\n", address,id,esp_err_to_name(err));
        }
        uint8_t regs[] = {0x75,0x6B,0x1A,0x1B,0x1C,0x19,0x3B,0x3C};
        for (unsigned i=0;i<sizeof(regs);++i) {
            uint8_t id=0xFF;
            esp_err_t err=i2c_master_write_read_device(I2C_NUM_0,0x68,&regs[i],1,&id,1,pdMS_TO_TICKS(20));
            printf("reg=%02x repeated=%02x %s ",regs[i],id,esp_err_to_name(err));
            id=0xFF;
            err=i2c_master_write_to_device(I2C_NUM_0,0x68,&regs[i],1,pdMS_TO_TICKS(20));
            if (err==ESP_OK) err=i2c_master_read_from_device(I2C_NUM_0,0x68,&id,1,pdMS_TO_TICKS(20));
            printf("split=%02x %s\n",id,esp_err_to_name(err));
        }
        vTaskDelay(pdMS_TO_TICKS(400));
    }
    i2c_driver_delete(I2C_NUM_0);
}

void run_i2c_register_probe(void)
{
    while (1) {
        check(100000);
        check(400000);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

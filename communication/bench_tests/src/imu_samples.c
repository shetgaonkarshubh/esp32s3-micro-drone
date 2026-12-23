#include <stdio.h>
#include <math.h>
#include "mpu6050.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

void run_imu_samples(void)
{
    mpu6050_dev_t imu;
    esp_err_t result = mpu6050_init(&imu, 500, 35);
    printf("INIT %s WHO_AM_I=%02x\n", esp_err_to_name(result), imu.who_am_i);
    if (result != ESP_OK) return;
    result = mpu6050_calibrate_gyro(&imu, 500, 2);
    printf("CALIBRATION %s\n", esp_err_to_name(result));
    for (;;) {
        unsigned ok=0, fail=0;
        mpu6050_data_t sample={0};
        for (int i=0;i<250;++i) {
            if (mpu6050_read(&imu,&sample)==ESP_OK) ++ok; else ++fail;
            vTaskDelay(pdMS_TO_TICKS(2));
        }
        float n=sqrtf(sample.ax_g*sample.ax_g+sample.ay_g*sample.ay_g+sample.az_g*sample.az_g);
        printf("IMU data accel=%.3f,%.3f,%.3f g norm=%.3f gyro=%.3f,%.3f,%.3f dps temp=%.1f samples=%u errors=%u\n",
               sample.ax_g,sample.ay_g,sample.az_g,n,sample.gx_dps,sample.gy_dps,sample.gz_dps,sample.temp_c,ok,fail);
    }
}

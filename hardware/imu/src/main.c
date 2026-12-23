#include <math.h>
#include <stdio.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mpu6050.h"

static const char *TAG = "imu_main";

#define LOOP_HZ        500.0f
#define LOOP_PERIOD_US 2000   // 2 ms (500 Hz)
#define LPF_CUTOFF_HZ  35.0f  // 2nd-order Butterworth LPF cutoff

static mpu6050_dev_t s_imu;
static TaskHandle_t s_imu_task_handle = NULL;

static void imu_timer_cb(void *arg) {
    (void)arg;
    if (s_imu_task_handle != NULL) {
        xTaskNotifyGive(s_imu_task_handle);
    }
}

static void imu_task(void *arg) {
    (void)arg;
    const float dt = 1.0f / LOOP_HZ;
    float roll_deg = 0.0f;
    float pitch_deg = 0.0f;
    uint32_t tick = 0;

    // Seed initial angles from accelerometer
    mpu6050_data_t d;
    if (mpu6050_read(&s_imu, &d) == ESP_OK) {
        roll_deg = atan2f(d.ay_g, d.az_g) * (180.0f / (float)M_PI);
        pitch_deg = atan2f(-d.ax_g, sqrtf(d.ay_g * d.ay_g + d.az_g * d.az_g)) * (180.0f / (float)M_PI);
    }

    ESP_LOGI(TAG, "Core %d IMU loop running at %.0f Hz. Tilt IMU to verify Roll/Pitch.",
             xPortGetCoreID(), LOOP_HZ);

    while (1) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        if (mpu6050_read(&s_imu, &d) != ESP_OK) {
            if ((tick % 250) == 0) {
                ESP_LOGW(TAG, "I2C read error");
            }
            tick++;
            continue;
        }

        // Complementary filter for Step 1 bench verification
        float accel_roll = atan2f(d.ay_filt_g, d.az_filt_g) * (180.0f / (float)M_PI);
        float accel_pitch = atan2f(-d.ax_filt_g,
                                   sqrtf(d.ay_filt_g * d.ay_filt_g + d.az_filt_g * d.az_filt_g))
                          * (180.0f / (float)M_PI);

        roll_deg = 0.98f * (roll_deg + d.gx_filt_dps * dt) + 0.02f * accel_roll;
        pitch_deg = 0.98f * (pitch_deg + d.gy_filt_dps * dt) + 0.02f * accel_pitch;

        // Print at 10 Hz (every 50 ticks) so serial output stays readable
        if ((tick % 50) == 0) {
            printf("Roll=%6.2f deg | Pitch=%6.2f deg | Gyro=[%6.1f, %6.1f, %6.1f] dps | "
                   "Accel=[%5.2f, %5.2f, %5.2f] g | T=%.1f C\n",
                   roll_deg, pitch_deg,
                   d.gx_filt_dps, d.gy_filt_dps, d.gz_filt_dps,
                   d.ax_filt_g, d.ay_filt_g, d.az_filt_g,
                   d.temp_c);
        }
        tick++;
    }
}

void app_main(void) {
    ESP_LOGI(TAG, "=== ESP32-S3-N16R8 MPU-6050 Bench Test (ESP-IDF) ===");

    esp_err_t err = mpu6050_init(&s_imu, LOOP_HZ, LPF_CUTOFF_HZ);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "MPU-6050 init failed (%s). Halting.", esp_err_to_name(err));
        while (1) {
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }

    // 1-second gyro bias calibration (500 samples @ 2 ms)
    ESP_ERROR_CHECK(mpu6050_calibrate_gyro(&s_imu, 500, 2));

    // Pin deterministic IMU task to Core 1
    xTaskCreatePinnedToCore(imu_task, "imu_task", 4096, NULL, 10, &s_imu_task_handle, 1);

    // Wake Core 1 task every 2 ms via esp_timer
    esp_timer_handle_t timer = NULL;
    const esp_timer_create_args_t timer_args = {
        .callback = &imu_timer_cb,
        .arg = NULL,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "imu_tick",
    };
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer, LOOP_PERIOD_US));
}

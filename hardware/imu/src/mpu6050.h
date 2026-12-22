#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// ESP32-S3-N16R8 safe I2C pins for GY-521 (MPU-6050)
#define MPU6050_I2C_PORT      I2C_NUM_0
#define MPU6050_I2C_SDA_PIN   9
#define MPU6050_I2C_SCL_PIN   8
#define MPU6050_I2C_FREQ_HZ   400000
#define MPU6050_I2C_ADDR      0x68

typedef struct {
    // Raw scaled readings (bias-corrected for gyro)
    float ax_g;
    float ay_g;
    float az_g;
    float gx_dps;
    float gy_dps;
    float gz_dps;
    float temp_c;

    // 2nd-order Butterworth LPF outputs
    float ax_filt_g;
    float ay_filt_g;
    float az_filt_g;
    float gx_filt_dps;
    float gy_filt_dps;
    float gz_filt_dps;
} mpu6050_data_t;

typedef struct {
    float x1, x2;
    float y1, y2;
    float b0, b1, b2;
    float a1, a2;
} biquad_lpf_t;

typedef struct {
    uint8_t addr;
    uint8_t who_am_i;
    float gyro_bias_dps[3];
    bool calibrated;
    biquad_lpf_t accel_lpf[3];
    biquad_lpf_t gyro_lpf[3];
} mpu6050_dev_t;

/**
 * @brief Initialize I2C0 at 400 kHz, probe WHO_AM_I, wake MPU-6050,
 *        configure DLPF/sample-rate/ranges, and initialize biquad LPFs.
 */
esp_err_t mpu6050_init(mpu6050_dev_t *dev, float loop_hz, float lpf_cutoff_hz);

/**
 * @brief Scan I2C0 bus and log all responding 7-bit addresses.
 */
void mpu6050_scan_bus(void);

/**
 * @brief Average `samples` gyro readings while stationary to compute bias.
 */
esp_err_t mpu6050_calibrate_gyro(mpu6050_dev_t *dev, int samples, int delay_ms);

/**
 * @brief Perform a 14-byte burst read from 0x3B, scale, subtract gyro bias,
 *        and update 2nd-order Butterworth LPF states.
 */
esp_err_t mpu6050_read(mpu6050_dev_t *dev, mpu6050_data_t *out);

#ifdef __cplusplus
}
#endif

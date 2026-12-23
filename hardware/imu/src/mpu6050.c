#include "mpu6050.h"

#include <math.h>
#include <string.h>
#include "driver/i2c.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "mpu6050";

// MPU-6050 Register Map
#define REG_SMPLRT_DIV    0x19
#define REG_CONFIG        0x1A
#define REG_GYRO_CONFIG   0x1B
#define REG_ACCEL_CONFIG  0x1C
#define REG_ACCEL_XOUT_H  0x3B
#define REG_PWR_MGMT_1    0x6B
#define REG_WHO_AM_I      0x75

// Full-scale sensitivities: ±8g (4096 LSB/g), ±2000 dps (16.4 LSB/(dps))
#define ACCEL_SENS_8G     4096.0f
#define GYRO_SENS_2000DPS 16.4f

static void biquad_init_butterworth(biquad_lpf_t *f, float sample_hz, float cutoff_hz) {
    memset(f, 0, sizeof(*f));
    const float fr = sample_hz / cutoff_hz;
    const float ohm = tanf((float)M_PI / fr);
    const float c = 1.0f + 2.0f * cosf((float)M_PI / 4.0f) * ohm + ohm * ohm;

    f->b0 = (ohm * ohm) / c;
    f->b1 = 2.0f * f->b0;
    f->b2 = f->b0;
    f->a1 = 2.0f * (ohm * ohm - 1.0f) / c;
    f->a2 = (1.0f - 2.0f * cosf((float)M_PI / 4.0f) * ohm + ohm * ohm) / c;
}

static inline float biquad_apply(biquad_lpf_t *f, float x) {
    const float y = f->b0 * x + f->b1 * f->x1 + f->b2 * f->x2
                  - f->a1 * f->y1 - f->a2 * f->y2;
    f->x2 = f->x1;
    f->x1 = x;
    f->y2 = f->y1;
    f->y1 = y;
    return y;
}

static esp_err_t i2c_write_reg(uint8_t addr, uint8_t reg, uint8_t val) {
    uint8_t buf[2] = {reg, val};
    return i2c_master_write_to_device(
        MPU6050_I2C_PORT, addr, buf, sizeof(buf), pdMS_TO_TICKS(20));
}

static esp_err_t i2c_read_regs(uint8_t addr, uint8_t start_reg, uint8_t *dst, size_t len) {
    return i2c_master_write_read_device(
        MPU6050_I2C_PORT, addr, &start_reg, 1, dst, len, pdMS_TO_TICKS(8));
}

void mpu6050_scan_bus(void) {
    ESP_LOGI(TAG, "Scanning I2C0 (SDA=GPIO%d, SCL=GPIO%d)...",
             MPU6050_I2C_SDA_PIN, MPU6050_I2C_SCL_PIN);
    int found = 0;
    for (uint8_t addr = 0x08; addr < 0x78; addr++) {
        i2c_cmd_handle_t cmd = i2c_cmd_link_create();
        i2c_master_start(cmd);
        i2c_master_write_byte(cmd, (addr << 1) | I2C_MASTER_WRITE, true);
        i2c_master_stop(cmd);
        esp_err_t err = i2c_master_cmd_begin(MPU6050_I2C_PORT, cmd, pdMS_TO_TICKS(20));
        i2c_cmd_link_delete(cmd);
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "  Found I2C device at 0x%02X", addr);
            found++;
        }
    }
    if (found == 0) {
        ESP_LOGW(TAG, "No I2C devices found! Check VCC/GND/SDA/SCL wiring.");
    }
}

esp_err_t mpu6050_init(mpu6050_dev_t *dev, float loop_hz, float lpf_cutoff_hz) {
    memset(dev, 0, sizeof(*dev));
    dev->addr = MPU6050_I2C_ADDR;

    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = MPU6050_I2C_SDA_PIN,
        .scl_io_num = MPU6050_I2C_SCL_PIN,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = MPU6050_I2C_FREQ_HZ,
        .clk_flags = 0,
    };
    esp_err_t err = i2c_param_config(MPU6050_I2C_PORT, &conf);
    if (err != ESP_OK) return err;

    err = i2c_driver_install(MPU6050_I2C_PORT, conf.mode, 0, 0, 0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return err;

    vTaskDelay(pdMS_TO_TICKS(50));

    // Probe WHO_AM_I (0x75)
    err = i2c_read_regs(dev->addr, REG_WHO_AM_I, &dev->who_am_i, 1);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read WHO_AM_I at 0x%02X (%s)",
                 dev->addr, esp_err_to_name(err));
        mpu6050_scan_bus();
        return err;
    }

    ESP_LOGI(TAG, "WHO_AM_I = 0x%02X (addr 0x%02X)", dev->who_am_i, dev->addr);
    if (dev->who_am_i != 0x68 && dev->who_am_i != 0x70 &&
        dev->who_am_i != 0x72 && dev->who_am_i != 0x98 &&
        dev->who_am_i != 0x75) {
        ESP_LOGE(TAG, "Unsupported WHO_AM_I (0x%02X)", dev->who_am_i);
        return ESP_ERR_INVALID_RESPONSE;
    }

    // Wake up chip, select PLL with X-axis gyro reference
    err = i2c_write_reg(dev->addr, REG_PWR_MGMT_1, 0x01);
    if (err != ESP_OK) return err;
    vTaskDelay(pdMS_TO_TICKS(50));

    // DLPF_CFG = 3 -> 42 Hz gyro / 44 Hz accel LPF, 1 kHz internal sample rate
    err = i2c_write_reg(dev->addr, REG_CONFIG, 0x03);
    if (err != ESP_OK) return err;

    // SMPLRT_DIV = 1 -> 1000 / (1 + 1) = 500 Hz (2 ms)
    uint8_t div = (loop_hz >= 450.0f) ? 1 : 3;
    err = i2c_write_reg(dev->addr, REG_SMPLRT_DIV, div);
    if (err != ESP_OK) return err;

    // ±2000 dps full-scale
    err = i2c_write_reg(dev->addr, REG_GYRO_CONFIG, 0x18);
    if (err != ESP_OK) return err;

    // ±8g full-scale
    err = i2c_write_reg(dev->addr, REG_ACCEL_CONFIG, 0x10);
    if (err != ESP_OK) return err;

    // The team's GY-521 reports 0x75. Its register map and sensor readings
    // passed a live bench test, but the exact chip variant is unidentified.
    // Verify that its configuration actually took effect before calibration.
    if (dev->who_am_i == 0x75) {
        const uint8_t regs[] = {REG_PWR_MGMT_1, REG_CONFIG, REG_SMPLRT_DIV,
                                REG_GYRO_CONFIG, REG_ACCEL_CONFIG};
        const uint8_t expected[] = {0x01, 0x03, div, 0x18, 0x10};
        for (unsigned i = 0; i < sizeof(regs); ++i) {
            uint8_t actual = 0;
            err = i2c_read_regs(dev->addr, regs[i], &actual, 1);
            if (err != ESP_OK) return err;
            if (actual != expected[i]) {
                ESP_LOGE(TAG, "IMU variant 0x75 config mismatch at 0x%02X: 0x%02X",
                         regs[i], actual);
                return ESP_ERR_INVALID_RESPONSE;
            }
        }
        ESP_LOGW(TAG, "GY-521 variant 0x75: configuration verified; calibrate before flight");
    }

    for (int i = 0; i < 3; i++) {
        biquad_init_butterworth(&dev->accel_lpf[i], loop_hz, lpf_cutoff_hz);
        biquad_init_butterworth(&dev->gyro_lpf[i], loop_hz, lpf_cutoff_hz);
    }

    ESP_LOGI(TAG, "MPU-6050 ready (I2C=%d Hz, loop=%.0f Hz, LPF=%.0f Hz)",
             MPU6050_I2C_FREQ_HZ, loop_hz, lpf_cutoff_hz);
    return ESP_OK;
}

static esp_err_t mpu6050_read_raw_scaled(mpu6050_dev_t *dev,
                                         float accel[3],
                                         float gyro[3],
                                         float *temp_c) {
    uint8_t raw[14];
    esp_err_t err = i2c_read_regs(dev->addr, REG_ACCEL_XOUT_H, raw, sizeof(raw));
    if (err != ESP_OK) return err;

    int16_t ax = (int16_t)((raw[0] << 8) | raw[1]);
    int16_t ay = (int16_t)((raw[2] << 8) | raw[3]);
    int16_t az = (int16_t)((raw[4] << 8) | raw[5]);
    int16_t tp = (int16_t)((raw[6] << 8) | raw[7]);
    int16_t gx = (int16_t)((raw[8] << 8) | raw[9]);
    int16_t gy = (int16_t)((raw[10] << 8) | raw[11]);
    int16_t gz = (int16_t)((raw[12] << 8) | raw[13]);

    accel[0] = (float)ax / ACCEL_SENS_8G;
    accel[1] = (float)ay / ACCEL_SENS_8G;
    accel[2] = (float)az / ACCEL_SENS_8G;

    *temp_c = ((float)tp / 340.0f) + 36.53f;

    gyro[0] = ((float)gx / GYRO_SENS_2000DPS) - dev->gyro_bias_dps[0];
    gyro[1] = ((float)gy / GYRO_SENS_2000DPS) - dev->gyro_bias_dps[1];
    gyro[2] = ((float)gz / GYRO_SENS_2000DPS) - dev->gyro_bias_dps[2];
    return ESP_OK;
}

esp_err_t mpu6050_calibrate_gyro(mpu6050_dev_t *dev, int samples, int delay_ms) {
    dev->calibrated = false;
    if (samples <= 0 || delay_ms < 0) {
        return ESP_ERR_INVALID_ARG;
    }
    ESP_LOGI(TAG, "Calibrating gyro (%d samples)... keep IMU flat & still!", samples);
    memset(dev->gyro_bias_dps, 0, sizeof(dev->gyro_bias_dps));

    double sum[3] = {0.0, 0.0, 0.0};
    double squares[3] = {0.0, 0.0, 0.0};
    int valid = 0;
    for (int i = 0; i < samples; i++) {
        float a[3], g[3], t;
        if (mpu6050_read_raw_scaled(dev, a, g, &t) == ESP_OK) {
            float norm = sqrtf(a[0]*a[0] + a[1]*a[1] + a[2]*a[2]);
            if (norm < 0.85f || norm > 1.15f) {
                ESP_LOGE(TAG, "Gyro calibration aborted: acceleration outside stationary range.");
                return ESP_FAIL;
            }
            for (unsigned axis = 0; axis < 3; ++axis) {
                sum[axis] += g[axis];
                squares[axis] += (double)g[axis] * g[axis];
            }
            valid++;
        }
        vTaskDelay(pdMS_TO_TICKS(delay_ms));
    }

    if (valid == 0 || valid < samples - samples / 10) {
        ESP_LOGE(TAG, "Gyro calibration failed: %d/%d valid samples.", valid, samples);
        return ESP_FAIL;
    }
    for (unsigned axis = 0; axis < 3; ++axis) {
        double mean = sum[axis] / valid;
        double variance = fmax(0.0, squares[axis] / valid - mean * mean);
        if (fabs(mean) > 10.0 || variance > 4.0) {
            ESP_LOGE(TAG, "Gyro calibration failed: movement or excessive bias on axis %u.",
                     axis);
            return ESP_FAIL;
        }
    }
    dev->gyro_bias_dps[0] = (float)(sum[0] / valid);
    dev->gyro_bias_dps[1] = (float)(sum[1] / valid);
    dev->gyro_bias_dps[2] = (float)(sum[2] / valid);
    dev->calibrated = true;

    ESP_LOGI(TAG, "Gyro bias (dps): X=%.3f, Y=%.3f, Z=%.3f",
             dev->gyro_bias_dps[0], dev->gyro_bias_dps[1], dev->gyro_bias_dps[2]);
    return ESP_OK;
}

esp_err_t mpu6050_read(mpu6050_dev_t *dev, mpu6050_data_t *out) {
    float a[3], g[3], t;
    esp_err_t err = mpu6050_read_raw_scaled(dev, a, g, &t);
    if (err != ESP_OK) return err;

    out->ax_g = a[0];
    out->ay_g = a[1];
    out->az_g = a[2];
    out->gx_dps = g[0];
    out->gy_dps = g[1];
    out->gz_dps = g[2];
    out->temp_c = t;

    out->ax_filt_g = biquad_apply(&dev->accel_lpf[0], a[0]);
    out->ay_filt_g = biquad_apply(&dev->accel_lpf[1], a[1]);
    out->az_filt_g = biquad_apply(&dev->accel_lpf[2], a[2]);
    out->gx_filt_dps = biquad_apply(&dev->gyro_lpf[0], g[0]);
    out->gy_filt_dps = biquad_apply(&dev->gyro_lpf[1], g[1]);
    out->gz_filt_dps = biquad_apply(&dev->gyro_lpf[2], g[2]);
    return ESP_OK;
}

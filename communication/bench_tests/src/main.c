void run_i2c_scan(void);
void run_i2c_register_probe(void);
void run_imu_samples(void);
void run_motor1(void);
void run_motor27_wifi(void);

void app_main(void)
{
#if defined(BENCH_I2C_SCAN)
    run_i2c_scan();
#elif defined(BENCH_I2C_REGISTERS)
    run_i2c_register_probe();
#elif defined(BENCH_IMU_SAMPLES)
    run_imu_samples();
#elif defined(BENCH_MOTOR1)
    run_motor1();
#elif defined(BENCH_MOTOR27_WIFI)
    run_motor27_wifi();
#else
#error "Select one of the bench-test PlatformIO environments."
#endif
}

#ifndef MADGWICK_H
#define MADGWICK_H

#include <stdbool.h>

/*
 * 6-DOF Madgwick quaternion AHRS (accelerometer + gyroscope, no magnetometer).
 * Body frame: X forward, Y left, Z up (right-hand rule).
 */
typedef struct {
    float q0, q1, q2, q3; /* unit quaternion (w, x, y, z) */
    float beta;           /* gradient-descent gain (typical 0.04 - 0.15) */
    bool initialized;
} madgwick_t;

void madgwick_init(madgwick_t *ahrs, float beta);
void madgwick_reset(madgwick_t *ahrs);

/*
 * Initialize quaternion tilt directly from a stationary gravity vector
 * (eliminates slow startup convergence).
 */
void madgwick_init_from_accel(madgwick_t *ahrs, float ax, float ay, float az);

/*
 * Update quaternion with body-frame accel (g) and gyro (deg/s) over dt (s).
 */
void madgwick_update_imu(madgwick_t *ahrs,
                         float gx_dps, float gy_dps, float gz_dps,
                         float ax_g, float ay_g, float az_g,
                         float dt_s);

/* Convert current quaternion to ZYX Euler angles (degrees). */
void madgwick_get_euler_deg(const madgwick_t *ahrs,
                            float *roll_deg, float *pitch_deg, float *yaw_deg);

#endif /* MADGWICK_H */

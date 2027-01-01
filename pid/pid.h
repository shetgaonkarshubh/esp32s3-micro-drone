#ifndef PID_H
#define PID_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float kp;
    float ki;
    float kd;
    float integral_limit;
    float output_limit;
} pid_axis_gains_t;

typedef struct {
    float integral;
    float prev_measured;
    float filtered_derivative;
    bool initialized;
} pid_axis_state_t;

typedef struct {
    pid_axis_gains_t gains[3];      /* 0=roll, 1=pitch, 2=yaw */
    pid_axis_state_t state[3];      /* 0=roll, 1=pitch, 2=yaw */
    float roll_deg;
    float pitch_deg;
    bool attitude_valid;
    bool armed;
} pid_controller_t;

typedef struct {
    /* Body frame: X forward, Y left, Z up. Right-hand rule rates. */
    float accel_g[3];
    float gyro_dps[3];
    float dt_s;
    bool imu_ok;
    bool arm_request;
    float throttle;     /* 0.0 .. 1.0 */
    float roll_cmd;     /* -1.0 .. 1.0 */
    float pitch_cmd;    /* -1.0 .. 1.0 */
    float yaw_cmd;      /* -1.0 .. 1.0 */
} pid_input_t;

typedef struct {
    bool armed;
    float roll_deg;
    float pitch_deg;
    float correction[3]; /* roll, pitch, yaw mixer terms (PWM counts) */
    float mix_scale;     /* 1.0 when unsaturated */
    uint16_t motor[4];   /* 0..1023: FL, FR, RR, RL */
} pid_output_t;

void pid_init(pid_controller_t *ctrl);
void pid_disarm(pid_controller_t *ctrl);
void pid_step(pid_controller_t *ctrl, const pid_input_t *in, pid_output_t *out);

/* Returns common correction scale (1.0 if no motor hits 0..1023 limits). */
float pid_mix_quad_x(float throttle_duty,
                     float roll, float pitch, float yaw,
                     uint16_t motor[4]);

#endif /* PID_H */

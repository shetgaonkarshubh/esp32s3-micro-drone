#include "pid.h"
#include "pid_config.h"

#include <math.h>
#include <string.h>

#define RAD_TO_DEG 57.2957795131f

static float clampf(float v, float lo, float hi)
{
    return fminf(fmaxf(v, lo), hi);
}

void pid_init(pid_controller_t *ctrl)
{
    memset(ctrl, 0, sizeof(*ctrl));
    ctrl->gains[0] = (pid_axis_gains_t){
        PID_ROLL_KP, PID_ROLL_KI, PID_ROLL_KD,
        PID_ROLL_I_LIMIT, PID_ROLL_OUT_LIMIT
    };
    ctrl->gains[1] = (pid_axis_gains_t){
        PID_PITCH_KP, PID_PITCH_KI, PID_PITCH_KD,
        PID_PITCH_I_LIMIT, PID_PITCH_OUT_LIMIT
    };
    ctrl->gains[2] = (pid_axis_gains_t){
        PID_YAW_KP, PID_YAW_KI, PID_YAW_KD,
        PID_YAW_I_LIMIT, PID_YAW_OUT_LIMIT
    };
}

void pid_disarm(pid_controller_t *ctrl)
{
    ctrl->armed = false;
    memset(ctrl->state, 0, sizeof(ctrl->state));
}

static void rotate_imu_to_body(const float in[3], float out[3])
{
#if PID_IMU_ORIENTATION == PID_IMU_UPSIDE_DOWN_X
    /* 180 deg about X: X stays forward, Y and Z invert (det = +1). */
    out[0] =  in[0];
    out[1] = -in[1];
    out[2] = -in[2];
#elif PID_IMU_ORIENTATION == PID_IMU_UPSIDE_DOWN_Y
    /* 180 deg about Y: Y stays left, X and Z invert (det = +1). */
    out[0] = -in[0];
    out[1] =  in[1];
    out[2] = -in[2];
#else
    /* PID_IMU_NORMAL: sensor frame matches body frame. */
    out[0] = in[0];
    out[1] = in[1];
    out[2] = in[2];
#endif
}

static bool update_attitude(pid_controller_t *ctrl,
                            const float accel_g[3],
                            const float gyro_dps[3],
                            float dt_s,
                            bool imu_ok)
{
    if (!imu_ok || !isfinite(dt_s) ||
        dt_s < 0.0005f || dt_s > 0.010f) {
        ctrl->attitude_valid = false;
        return false;
    }
    for (int i = 0; i < 3; ++i) {
        if (!isfinite(accel_g[i]) || !isfinite(gyro_dps[i])) {
            ctrl->attitude_valid = false;
            return false;
        }
    }

    const float ax = accel_g[0];
    const float ay = accel_g[1];
    const float az = accel_g[2];
    const float norm = sqrtf(ax * ax + ay * ay + az * az);
    const bool accel_ok = (norm >= 0.8f && norm <= 1.2f);
    if (!ctrl->attitude_valid && !accel_ok) {
        return false;
    }

    const float accel_roll = atan2f(ay, az) * RAD_TO_DEG;
    const float accel_pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
    if (!ctrl->attitude_valid) {
        if (fabsf(accel_roll) >= PID_MAX_VALID_TILT_DEG ||
            fabsf(accel_pitch) >= PID_MAX_VALID_TILT_DEG) {
            return false;
        }
        ctrl->roll_deg = accel_roll;
        ctrl->pitch_deg = accel_pitch;
        ctrl->attitude_valid = true;
        return true;
    }

    const float phi = ctrl->roll_deg / RAD_TO_DEG;
    const float theta = ctrl->pitch_deg / RAD_TO_DEG;
    const float sin_phi = sinf(phi);
    const float cos_phi = cosf(phi);
    const float cross = sin_phi * gyro_dps[1] + cos_phi * gyro_dps[2];
    const float dt = dt_s;

    float roll = ctrl->roll_deg + (gyro_dps[0] + tanf(theta) * cross) * dt;
    float pitch = ctrl->pitch_deg +
                  (cos_phi * gyro_dps[1] - sin_phi * gyro_dps[2]) * dt;

    if (accel_ok) {
        const float alpha = dt / (PID_ATTITUDE_TAU_S + dt);
        roll += alpha * remainderf(accel_roll - roll, 360.0f);
        pitch += alpha * (accel_pitch - pitch);
    }

    ctrl->roll_deg = remainderf(roll, 360.0f);
    ctrl->pitch_deg = pitch;

    if (!isfinite(ctrl->roll_deg) || !isfinite(ctrl->pitch_deg) ||
        fabsf(ctrl->roll_deg) >= PID_MAX_VALID_TILT_DEG ||
        fabsf(ctrl->pitch_deg) >= PID_MAX_VALID_TILT_DEG) {
        ctrl->attitude_valid = false;
        return false;
    }
    return true;
}

static float rate_pid_step(pid_axis_state_t *s, const pid_axis_gains_t *g,
                           float target, float measured, float dt)
{
    const float error = target - measured;
    float d_meas = 0.0f;
    if (s->initialized) {
        d_meas = (measured - s->prev_measured) / dt;
    }
    s->prev_measured = measured;
    s->initialized = true;
    s->filtered_derivative += dt / (PID_DERIVATIVE_TAU_S + dt) *
                              (d_meas - s->filtered_derivative);

    /* Derivative on measurement avoids kick on sudden stick changes. */
    const float pd = g->kp * error - g->kd * s->filtered_derivative;
    const float next_i = clampf(s->integral + g->ki * error * dt,
                                -g->integral_limit, g->integral_limit);
    const float proposed = pd + next_i;
    if ((proposed <= g->output_limit || error < 0.0f) &&
        (proposed >= -g->output_limit || error > 0.0f)) {
        s->integral = next_i;
    }
    return clampf(pd + s->integral, -g->output_limit, g->output_limit);
}

float pid_mix_quad_x(float throttle_duty,
                     float roll, float pitch, float yaw,
                     uint16_t motor[4])
{
    memset(motor, 0, 4 * sizeof(*motor));
    if (!isfinite(throttle_duty) || !isfinite(roll) ||
        !isfinite(pitch) || !isfinite(yaw) || throttle_duty <= 0.0f) {
        return 0.0f;
    }

    throttle_duty = clampf(throttle_duty, PID_MIN_SPIN_DUTY, PID_MAX_DUTY);

    /*
     * X-quad viewed from above (M1=FL CCW, M2=FR CW, M3=RR CCW, M4=RL CW):
     *   +roll  lifts left side  (M1, M4 up; M2, M3 down)
     *   +pitch lifts rear side  (M3, M4 up; M1, M2 down)
     *   +yaw   CCW body torque  (CW props M2, M4 up; CCW props M1, M3 down)
     */
    const float corr[4] = {
        roll - pitch - yaw,   /* M1 FL */
        -roll - pitch + yaw,  /* M2 FR */
        -roll + pitch - yaw,  /* M3 RR */
        roll + pitch + yaw,   /* M4 RL */
    };

    float scale = 1.0f;
    for (int i = 0; i < 4; ++i) {
        if (corr[i] > 0.0f) {
            scale = fminf(scale, (PID_MAX_DUTY - throttle_duty) / corr[i]);
        } else if (corr[i] < 0.0f) {
            scale = fminf(scale, throttle_duty / -corr[i]);
        }
    }

    for (int i = 0; i < 4; ++i) {
        motor[i] = (uint16_t)lroundf(clampf(throttle_duty + scale * corr[i],
                                            0.0f, PID_MAX_DUTY));
    }
    return scale;
}

void pid_step(pid_controller_t *ctrl, const pid_input_t *in, pid_output_t *out)
{
    memset(out, 0, sizeof(*out));
    float accel_body[3];
    float gyro_body[3];
    rotate_imu_to_body(in->accel_g, accel_body);
    rotate_imu_to_body(in->gyro_dps, gyro_body);

    const bool attitude_ok = update_attitude(ctrl, accel_body, gyro_body,
                                             in->dt_s, in->imu_ok);
    out->roll_deg = ctrl->roll_deg;
    out->pitch_deg = ctrl->pitch_deg;

    if (!attitude_ok || !in->arm_request) {
        pid_disarm(ctrl);
        return;
    }

    if (!ctrl->armed) {
        /* Safe arming requires zero throttle and near-level attitude. */
        if (in->throttle > 0.0f ||
            fabsf(ctrl->roll_deg) > PID_ARM_MAX_TILT_DEG ||
            fabsf(ctrl->pitch_deg) > PID_ARM_MAX_TILT_DEG) {
            return;
        }
        ctrl->armed = true;
    }

    out->armed = true;
    if (in->throttle <= 0.0f) {
        memset(ctrl->state, 0, sizeof(ctrl->state));
        return;
    }

    const float target_roll = PID_MAX_TILT_DEG * clampf(in->roll_cmd, -1.0f, 1.0f);
    const float target_pitch = PID_MAX_TILT_DEG * clampf(in->pitch_cmd, -1.0f, 1.0f);
    const float rate_target[3] = {
        clampf(PID_ANGLE_KP * (target_roll - ctrl->roll_deg),
               -PID_MAX_RATE_DPS, PID_MAX_RATE_DPS),
        clampf(PID_ANGLE_KP * (target_pitch - ctrl->pitch_deg),
               -PID_MAX_RATE_DPS, PID_MAX_RATE_DPS),
        PID_MAX_YAW_RATE_DPS * clampf(in->yaw_cmd, -1.0f, 1.0f),
    };

    float prev_i[3];
    for (int axis = 0; axis < 3; ++axis) {
        prev_i[axis] = ctrl->state[axis].integral;
        out->correction[axis] = rate_pid_step(&ctrl->state[axis],
                                              &ctrl->gains[axis],
                                              rate_target[axis],
                                              gyro_body[axis],
                                              in->dt_s);
    }

    const float throttle_duty = PID_MAX_DUTY * clampf(in->throttle, 0.0f, 1.0f);
    out->mix_scale = pid_mix_quad_x(throttle_duty,
                                    out->correction[0],
                                    out->correction[1],
                                    out->correction[2],
                                    out->motor);

    if (out->mix_scale < 0.999f) {
        /* Roll back integrators when the mixer saturates. */
        for (int axis = 0; axis < 3; ++axis) {
            ctrl->state[axis].integral = prev_i[axis];
        }
    }
}

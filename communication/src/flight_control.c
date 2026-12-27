#include "flight_control.h"

#include <math.h>
#include <string.h>

#define RAD_TO_DEG            57.2957795131f
#define MAX_TILT_DEG          30.0f
#define ARM_TILT_DEG          15.0f
#define MAX_RATE_DPS          180.0f
#define MAX_YAW_RATE_DPS      120.0f
#define ANGLE_KP              4.0f
#define ATTITUDE_TAU_S        0.10f
#define DERIVATIVE_TAU_S      0.025f
#define ARM_TIMEOUT_S         0.30f
#define MAX_DUTY              1023.0f

// Initial conservative gains in PWM counts per angular rate unit.
// Tune on the bench for the actual motors, frame and propellers.
typedef struct {
    float kp, ki, kd, integral_limit, output_limit;
} rate_gains_t;

static const rate_gains_t gains[3] = {
    {1.2f, 0.8f, 0.004f, 100.0f, 200.0f}, // roll
    {1.2f, 0.8f, 0.004f, 100.0f, 200.0f}, // pitch
    {0.8f, 0.3f, 0.000f,  60.0f, 120.0f}, // yaw rate
};

static float clampf(float value, float lower, float upper)
{
    return fminf(fmaxf(value, lower), upper);
}

void flight_controller_init(flight_controller_t *controller)
{
    memset(controller, 0, sizeof(*controller));
    controller->arm_state = FLIGHT_WAIT_DISARM;
}

void flight_controller_disarm(flight_controller_t *controller)
{
    controller->arm_state = FLIGHT_WAIT_DISARM;
    controller->arming_time_s = 0.0f;
    memset(controller->rate_pid, 0, sizeof(controller->rate_pid));
}

static bool update_attitude(flight_controller_t *controller,
                            const flight_control_input_t *input)
{
    if (!input->imu_ok || !isfinite(input->dt_s) ||
        input->dt_s < 0.0005f || input->dt_s > 0.010f) {
        controller->attitude_valid = false;
        return false;
    }
    for (unsigned axis = 0; axis < 3; ++axis) {
        if (!isfinite(input->accel_g[axis]) || !isfinite(input->gyro_dps[axis])) {
            controller->attitude_valid = false;
            return false;
        }
    }

    const float ax = input->accel_g[0];
    const float ay = input->accel_g[1];
    const float az = input->accel_g[2];
    const float norm = sqrtf(ax * ax + ay * ay + az * az);
    // During substantial translational acceleration, trust the gyro prediction.
    const bool accel_reliable = norm >= 0.8f && norm <= 1.2f;
    if (!controller->attitude_valid && !accel_reliable) {
        return false;
    }

    const float accel_roll = atan2f(ay, az) * RAD_TO_DEG;
    const float accel_pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
    if (!controller->attitude_valid) {
        if (fabsf(accel_roll) >= 75.0f || fabsf(accel_pitch) >= 75.0f) {
            return false;
        }
        controller->roll_deg = accel_roll;
        controller->pitch_deg = accel_pitch;
        controller->attitude_valid = true;
        return true;
    }

    // Body-rate prediction converted to Euler roll/pitch rates.
    const float phi = controller->roll_deg / RAD_TO_DEG;
    const float theta = controller->pitch_deg / RAD_TO_DEG;
    const float sin_phi = sinf(phi);
    const float cos_phi = cosf(phi);
    const float cross_rate = sin_phi * input->gyro_dps[1] +
                             cos_phi * input->gyro_dps[2];
    const float dt = input->dt_s;
    float roll = controller->roll_deg +
                 (input->gyro_dps[0] + tanf(theta) * cross_rate) * dt;
    float pitch = controller->pitch_deg +
                  (cos_phi * input->gyro_dps[1] - sin_phi * input->gyro_dps[2]) * dt;

    if (accel_reliable) {
        const float correction = dt / (ATTITUDE_TAU_S + dt);
        // Wrap roll correction near the -180/+180 boundary.
        float delta = remainderf(accel_roll - roll, 360.0f);
        roll += correction * delta;
        pitch += correction * (accel_pitch - pitch);
    }
    controller->roll_deg = remainderf(roll, 360.0f);
    controller->pitch_deg = pitch;
    // This is a near-level attitude controller; reject singular or inverted poses.
    if (!isfinite(roll) || !isfinite(pitch) || fabsf(pitch) >= 75.0f ||
        fabsf(controller->roll_deg) >= 75.0f) {
        controller->attitude_valid = false;
        return false;
    }
    return true;
}

static float rate_pid_step(rate_pid_t *pid, const rate_gains_t *gain,
                           float target, float measured, float dt)
{
    const float error = target - measured;
    float rate_derivative = 0.0f;
    if (pid->initialized) {
        rate_derivative = (measured - pid->previous_rate) / dt;
    }
    pid->previous_rate = measured;
    pid->initialized = true;
    pid->derivative += dt / (DERIVATIVE_TAU_S + dt) *
                       (rate_derivative - pid->derivative);

    const float proportional_derivative = gain->kp * error -
                                          gain->kd * pid->derivative;
    const float proposed_i = clampf(pid->integral + gain->ki * error * dt,
                                    -gain->integral_limit, gain->integral_limit);
    const float proposed = proportional_derivative + proposed_i;
    // Freeze integration when the error would drive an already-limited axis
    // further into saturation; allow integration in the recovery direction.
    if ((proposed <= gain->output_limit || error < 0.0f) &&
        (proposed >= -gain->output_limit || error > 0.0f)) {
        pid->integral = proposed_i;
    }
    return clampf(proportional_derivative + pid->integral,
                  -gain->output_limit, gain->output_limit);
}

float flight_mix_motors(float throttle, float roll, float pitch, float yaw,
                       uint16_t motor[4])
{
    memset(motor, 0, 4 * sizeof(*motor));
    if (!isfinite(throttle) || !isfinite(roll) || !isfinite(pitch) ||
        !isfinite(yaw) || throttle <= 0.0f) {
        return 0.0f;
    }
    throttle = clampf(throttle, 0.0f, MAX_DUTY);
    // X configuration viewed from above: FL and RR CCW (ACW), FR and RL CW.
    // Positive roll lifts the left side; positive pitch lifts the rear;
    // clockwise propellers (FR, RL) provide positive (CCW) body yaw torque.
    const float correction[4] = {
        roll - pitch - yaw, -roll - pitch + yaw,
        -roll + pitch - yaw, roll + pitch + yaw
    };
    float scale = 1.0f;
    for (unsigned i = 0; i < 4; ++i) {
        if (correction[i] > 0.0f) {
            scale = fminf(scale, (MAX_DUTY - throttle) / correction[i]);
        } else if (correction[i] < 0.0f) {
            scale = fminf(scale, throttle / -correction[i]);
        }
    }
    // Preserve collective throttle and relative axis corrections near limits.
    for (unsigned i = 0; i < 4; ++i) {
        motor[i] = (uint16_t)lroundf(clampf(throttle + scale * correction[i],
                                           0.0f, MAX_DUTY));
    }
    return scale;
}

static void calculate_motors(flight_controller_t *controller,
                             const flight_control_input_t *input,
                             uint16_t motor[4])
{
    if (input->throttle == 0) {
        memset(controller->rate_pid, 0, sizeof(controller->rate_pid));
        return;
    }

    const float target_angles[2] = {
        MAX_TILT_DEG * clampf((float)input->roll / 500.0f, -1.0f, 1.0f),
        MAX_TILT_DEG * clampf((float)input->pitch / 500.0f, -1.0f, 1.0f)
    };
    const float rate_targets[3] = {
        clampf(ANGLE_KP * (target_angles[0] - controller->roll_deg),
               -MAX_RATE_DPS, MAX_RATE_DPS),
        clampf(ANGLE_KP * (target_angles[1] - controller->pitch_deg),
               -MAX_RATE_DPS, MAX_RATE_DPS),
        MAX_YAW_RATE_DPS * clampf((float)input->yaw / 500.0f, -1.0f, 1.0f)
    };

    float correction[3];
    float prior_integral[3];
    for (unsigned axis = 0; axis < 3; ++axis) {
        rate_pid_t *pid = &controller->rate_pid[axis];
        prior_integral[axis] = pid->integral;
        correction[axis] = rate_pid_step(pid, &gains[axis],
                                         rate_targets[axis], input->gyro_dps[axis],
                                         input->dt_s);
    }

    const float throttle = MAX_DUTY * clampf((float)input->throttle / 1000.0f,
                                             0.0f, 1.0f);
    if (flight_mix_motors(throttle, correction[0], correction[1], correction[2],
                          motor) < 0.999f) {
        // Mixer saturation is a second anti-windup gate.
        for (unsigned axis = 0; axis < 3; ++axis) {
            controller->rate_pid[axis].integral = prior_integral[axis];
        }
    }
}

void flight_controller_step(flight_controller_t *controller,
                            const flight_control_input_t *input,
                            flight_control_output_t *output)
{
    memset(output, 0, sizeof(*output));
    const bool attitude_ok = update_attitude(controller, input);
    const uint8_t fpga_state = input->fpga_status & STATUS_ARM_MASK;
    const bool hardware_ok = input->telemetry_fresh &&
        !(input->fpga_status & (STATUS_WATCHDOG | STATUS_FAILSAFE | STATUS_KILL));

    if (!attitude_ok || !input->pilot_link_ok || !hardware_ok) {
        flight_controller_disarm(controller);
        // A fault can be cleared only by a fresh explicit pilot disarm, zero
        // throttle, a working IMU, and a released hardware kill switch.
        if (attitude_ok && input->pilot_link_ok && !input->pilot_arm &&
            input->throttle == 0 && input->telemetry_fresh &&
            fpga_state == STATUS_FAILSAFE_STATE && !(input->fpga_status & STATUS_KILL)) {
            output->flags = COMMAND_CLEAR_FAULT;
        }
        return;
    }
    if (!input->pilot_arm) {
        flight_controller_disarm(controller);
        if (input->throttle == 0 && fpga_state == STATUS_DISARMED) {
            controller->arm_state = FLIGHT_READY;
        }
        return;
    }

    switch (controller->arm_state) {
    case FLIGHT_READY:
        if (input->throttle != 0 || fpga_state != STATUS_DISARMED ||
            fabsf(controller->roll_deg) > ARM_TILT_DEG ||
            fabsf(controller->pitch_deg) > ARM_TILT_DEG) {
            flight_controller_disarm(controller);
            return;
        }
        controller->arm_state = FLIGHT_ARMING;
        controller->arming_time_s = 0.0f;
        output->flags = COMMAND_ARM;
        return;
    case FLIGHT_ARMING:
        controller->arming_time_s += input->dt_s;
        if (input->throttle != 0 ||
            (fpga_state != STATUS_DISARMED && fpga_state != STATUS_ARMED) ||
            controller->arming_time_s > ARM_TIMEOUT_S ||
            fabsf(controller->roll_deg) > ARM_TILT_DEG ||
            fabsf(controller->pitch_deg) > ARM_TILT_DEG) {
            flight_controller_disarm(controller);
            return;
        }
        if (fpga_state == STATUS_ARMED) {
            controller->arm_state = FLIGHT_ARMED;
        }
        // Acknowledgement still requires zero throttle for this entire step.
        output->flags = COMMAND_ARM;
        return;
    case FLIGHT_ARMED:
        if (fpga_state != STATUS_ARMED) {
            flight_controller_disarm(controller);
            return;
        }
        output->flags = COMMAND_ARM;
        calculate_motors(controller, input, output->motor);
        return;
    case FLIGHT_WAIT_DISARM:
    default:
        return;
    }
}

#include "pid.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static pid_input_t level_input(void)
{
    pid_input_t in = {
        /* Upside-down X-forward mounting reads -1g on Z when level. */
        .accel_g = {0.0f, 0.0f, -1.0f},
        .gyro_dps = {0.0f, 0.0f, 0.0f},
        .dt_s = 0.002f, /* 500 Hz */
        .imu_ok = true,
        .arm_request = true,
        .throttle = 0.0f,
    };
    return in;
}

static void test_level_hover(void)
{
    pid_controller_t ctrl;
    pid_output_t out;
    pid_init(&ctrl);

    pid_input_t in = level_input();
    pid_step(&ctrl, &in, &out);
    assert(out.armed);

    in.throttle = 0.5f;
    pid_step(&ctrl, &in, &out);
    assert(out.armed);
    /* Level upside-down sensor (-1g on raw Z) must report 0 deg roll/pitch. */
    assert(fabsf(out.roll_deg) < 1e-4f && fabsf(out.pitch_deg) < 1e-4f);
    assert(out.motor[0] == 512 && out.motor[1] == 512 &&
           out.motor[2] == 512 && out.motor[3] == 512);
}

static void test_upside_down_gyro_sign(void)
{
    pid_controller_t ctrl;
    pid_output_t out;
    pid_init(&ctrl);

    pid_input_t in = level_input();
    pid_step(&ctrl, &in, &out);
    assert(out.armed);

    /*
     * Body rotates +Y (nose down) at +20 deg/s.
     * With PID_IMU_UPSIDE_DOWN_X (x, -y, -z), raw gyro reads gy = -20 deg/s.
     * Controller must oppose nose-down by boosting front (M1, M2).
     */
    in.throttle = 0.5f;
    in.gyro_dps[1] = -20.0f;
    pid_step(&ctrl, &in, &out);
    assert(out.correction[1] < 0.0f);
    assert(out.motor[0] > 512 && out.motor[1] > 512);
    assert(out.motor[2] < 512 && out.motor[3] < 512);
}

static void test_roll_pitch_yaw_signs(void)
{
    uint16_t m[4];

    /* +roll lifts left (M1, M4) */
    assert(pid_mix_quad_x(500.0f, 50.0f, 0.0f, 0.0f, m) == 1.0f);
    assert(m[0] == 550 && m[3] == 550 && m[1] == 450 && m[2] == 450);

    /* +pitch lifts rear (M3, M4) */
    assert(pid_mix_quad_x(500.0f, 0.0f, 50.0f, 0.0f, m) == 1.0f);
    assert(m[2] == 550 && m[3] == 550 && m[0] == 450 && m[1] == 450);

    /* +yaw boosts CW props (M2, M4) */
    assert(pid_mix_quad_x(500.0f, 0.0f, 0.0f, 50.0f, m) == 1.0f);
    assert(m[1] == 550 && m[3] == 550 && m[0] == 450 && m[2] == 450);
}

static void test_mixer_saturation_and_antiwindup(void)
{
    pid_controller_t ctrl;
    pid_output_t out;
    pid_init(&ctrl);

    pid_input_t in = level_input();
    pid_step(&ctrl, &in, &out);
    assert(out.armed);

    /* Near max throttle with large roll error: mixer must scale down & freeze I */
    in.throttle = 0.98f;
    in.roll_cmd = 1.0f;
    pid_step(&ctrl, &in, &out);
    assert(out.mix_scale < 0.999f);
    assert(fabsf(ctrl.state[0].integral) < 1e-6f);
    for (int i = 0; i < 4; ++i) {
        assert(out.motor[i] <= 1023);
    }
}

static void test_safety_disarm_on_imu_loss_or_nonzero_throttle_arm(void)
{
    pid_controller_t ctrl;
    pid_output_t out;
    pid_init(&ctrl);

    /* Refuse to arm if throttle > 0 */
    pid_input_t in = level_input();
    in.throttle = 0.2f;
    pid_step(&ctrl, &in, &out);
    assert(!out.armed);
    assert(out.motor[0] == 0 && out.motor[1] == 0 &&
           out.motor[2] == 0 && out.motor[3] == 0);

    /* Arm properly at zero throttle, then drop IMU */
    in.throttle = 0.0f;
    pid_step(&ctrl, &in, &out);
    assert(out.armed);

    in.throttle = 0.4f;
    in.imu_ok = false;
    pid_step(&ctrl, &in, &out);
    assert(!out.armed);
    assert(out.motor[0] == 0 && out.motor[1] == 0 &&
           out.motor[2] == 0 && out.motor[3] == 0);
}

int main(void)
{
    test_level_hover();
    test_upside_down_gyro_sign();
    test_roll_pitch_yaw_signs();
    test_mixer_saturation_and_antiwindup();
    test_safety_disarm_on_imu_loss_or_nonzero_throttle_arm();
    printf("All PID host tests passed!\n");
    return 0;
}

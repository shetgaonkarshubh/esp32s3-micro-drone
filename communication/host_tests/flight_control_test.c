#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "flight_control.h"

static void zero_output(const flight_control_output_t *output)
{
    assert(output->motor[0] == 0 && output->motor[1] == 0 &&
           output->motor[2] == 0 && output->motor[3] == 0);
}

static flight_control_input_t level_input(void)
{
    return (flight_control_input_t){
        .accel_g = {0, 0, 1}, .gyro_dps = {0, 0, 0},
        .dt_s = 0.002f, .imu_ok = true, .pilot_link_ok = true,
        .telemetry_fresh = true, .fpga_status = STATUS_DISARMED
    };
}

static void arm(flight_controller_t *controller, flight_control_input_t *input,
                flight_control_output_t *output)
{
    input->pilot_arm = false;
    input->throttle = 0;
    input->fpga_status = STATUS_DISARMED;
    flight_controller_step(controller, input, output);
    assert(controller->arm_state == FLIGHT_READY && output->flags == 0);
    zero_output(output);

    input->pilot_arm = true;
    flight_controller_step(controller, input, output);
    assert(controller->arm_state == FLIGHT_ARMING && output->flags == COMMAND_ARM);
    zero_output(output);

    flight_controller_step(controller, input, output);
    assert(controller->arm_state == FLIGHT_ARMING);
    zero_output(output);

    input->fpga_status = STATUS_ARMED;
    flight_controller_step(controller, input, output);
    assert(controller->arm_state == FLIGHT_ARMED && output->flags == COMMAND_ARM);
    zero_output(output);
}

static void test_mixer(void)
{
    uint16_t motor[4];
    assert(flight_mix_motors(500, 0, 0, 0, motor) == 1.0f);
    for (unsigned i = 0; i < 4; ++i) assert(motor[i] == 500);

    flight_mix_motors(500, 100, 0, 0, motor);
    assert(motor[0] == 600 && motor[1] == 400 && motor[2] == 400 && motor[3] == 600);
    flight_mix_motors(500, 0, 100, 0, motor);
    assert(motor[0] == 400 && motor[1] == 400 && motor[2] == 600 && motor[3] == 600);
    flight_mix_motors(500, 0, 0, 100, motor);
    assert(motor[0] == 600 && motor[1] == 400 && motor[2] == 600 && motor[3] == 400);

    assert(flight_mix_motors(990, 200, -100, 50, motor) < 1.0f);
    unsigned sum = 0;
    for (unsigned i = 0; i < 4; ++i) {
        assert(motor[i] <= 1023);
        sum += motor[i];
    }
    assert(sum >= 3958 && sum <= 3962); // collective preserved despite clipping
    flight_mix_motors(0, 200, 200, 100, motor);
    for (unsigned i = 0; i < 4; ++i) assert(motor[i] == 0);
    flight_mix_motors(500, NAN, 0, 0, motor);
    for (unsigned i = 0; i < 4; ++i) assert(motor[i] == 0);
}

static void test_failsafe_and_control(void)
{
    flight_controller_t controller;
    flight_control_output_t output;
    flight_control_input_t input = level_input();
    flight_controller_init(&controller);

    // A command already armed at boot must not produce any arm request.
    input.pilot_arm = true;
    flight_controller_step(&controller, &input, &output);
    assert(controller.arm_state == FLIGHT_WAIT_DISARM && output.flags == 0);
    zero_output(&output);

    arm(&controller, &input, &output);
    input.throttle = 500;
    flight_controller_step(&controller, &input, &output);
    assert(output.flags == COMMAND_ARM);
    for (unsigned i = 0; i < 4; ++i) assert(output.motor[i] == 512);

    input.roll = 250;
    flight_controller_step(&controller, &input, &output);
    assert(output.motor[0] > output.motor[1] && output.motor[3] > output.motor[2]);

    // Integral must remain bounded even when the mixer has no headroom.
    input.throttle = 1000;
    for (unsigned i = 0; i < 2000; ++i) {
        flight_controller_step(&controller, &input, &output);
        assert(fabsf(controller.rate_pid[0].integral) <= 100.0f);
        for (unsigned m = 0; m < 4; ++m) assert(output.motor[m] <= 1023);
    }
    assert(fabsf(controller.rate_pid[0].integral) < 1.0f);

    // Loss and recovery never allow automatic re-arming.
    input.pilot_link_ok = false;
    flight_controller_step(&controller, &input, &output);
    zero_output(&output);
    assert(output.flags == 0 && controller.arm_state == FLIGHT_WAIT_DISARM);
    input.pilot_link_ok = true;
    input.fpga_status = STATUS_DISARMED;
    flight_controller_step(&controller, &input, &output);
    assert(output.flags == 0);
    zero_output(&output);

    input.roll = 0;
    arm(&controller, &input, &output);
    input.throttle = 500;
    input.imu_ok = false;
    flight_controller_step(&controller, &input, &output);
    assert(output.flags == 0);
    zero_output(&output);

    input.imu_ok = true;
    input.telemetry_fresh = false;
    flight_controller_step(&controller, &input, &output);
    zero_output(&output);
    assert(output.flags == 0);

    input.telemetry_fresh = true;
    input.pilot_arm = false;
    input.throttle = 0;
    input.fpga_status = STATUS_FAILSAFE_STATE | STATUS_FAILSAFE | STATUS_KILL;
    flight_controller_step(&controller, &input, &output);
    assert(output.flags == 0);
    input.fpga_status = STATUS_FAILSAFE_STATE | STATUS_FAILSAFE;
    flight_controller_step(&controller, &input, &output);
    assert(output.flags == COMMAND_CLEAR_FAULT);
    zero_output(&output);

    // If the FPGA has not acknowledged arm, throttle cancels arming.
    input = level_input();
    flight_controller_init(&controller);
    flight_controller_step(&controller, &input, &output);
    input.pilot_arm = true;
    flight_controller_step(&controller, &input, &output);
    input.throttle = 1;
    flight_controller_step(&controller, &input, &output);
    assert(output.flags == 0 && controller.arm_state == FLIGHT_WAIT_DISARM);
    zero_output(&output);

    // Acknowledgement with prematurely raised throttle must also be rejected.
    input = level_input();
    flight_controller_init(&controller);
    flight_controller_step(&controller, &input, &output);
    input.pilot_arm = true;
    flight_controller_step(&controller, &input, &output);
    input.throttle = 1;
    input.fpga_status = STATUS_ARMED;
    flight_controller_step(&controller, &input, &output);
    assert(output.flags == 0 && controller.arm_state == FLIGHT_WAIT_DISARM);
    zero_output(&output);

    // Timing overrun and stale telemetry while armed are both disarming faults.
    input = level_input();
    arm(&controller, &input, &output);
    input.dt_s = 0.050f;
    flight_controller_step(&controller, &input, &output);
    assert(output.flags == 0);
    zero_output(&output);

    input = level_input();
    arm(&controller, &input, &output);
    input.telemetry_fresh = false;
    flight_controller_step(&controller, &input, &output);
    assert(output.flags == 0);
    zero_output(&output);
}

static void test_attitude(void)
{
    flight_controller_t controller;
    flight_control_input_t input = level_input();
    flight_control_output_t output;
    flight_controller_init(&controller);
    input.accel_g[1] = 0.5f;
    input.accel_g[2] = sqrtf(0.75f);
    flight_controller_step(&controller, &input, &output);
    assert(fabsf(controller.roll_deg - 30.0f) < 0.01f);

    input.accel_g[1] = 0;
    input.accel_g[2] = 1;
    for (unsigned i = 0; i < 500; ++i) flight_controller_step(&controller, &input, &output);
    assert(fabsf(controller.roll_deg) < 0.1f);

    // Unreliable acceleration cannot change the level estimate by itself.
    input.accel_g[0] = 2.0f;
    const float prior_pitch = controller.pitch_deg;
    flight_controller_step(&controller, &input, &output);
    assert(fabsf(controller.pitch_deg - prior_pitch) < 0.01f);
}

int main(void)
{
    test_mixer();
    test_failsafe_and_control();
    test_attitude();
    puts("PASS: motor directions/range, collective desaturation, PID anti-windup, attitude and arm/failsafe sequencing");
    return 0;
}

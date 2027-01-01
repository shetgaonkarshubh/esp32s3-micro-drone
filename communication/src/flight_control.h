#ifndef FLIGHT_CONTROL_H
#define FLIGHT_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

#include "fpga_protocol.h"
#include "madgwick.h"

typedef enum {
    FLIGHT_WAIT_DISARM,
    FLIGHT_READY,
    FLIGHT_ARMING,
    FLIGHT_ARMED,
} flight_arm_state_t;

typedef struct {
    float integral;
    float previous_rate;
    float derivative;
    bool initialized;
} rate_pid_t;

typedef struct {
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    bool attitude_valid;
    madgwick_t ahrs;
    flight_arm_state_t arm_state;
    float arming_time_s;
    rate_pid_t rate_pid[3];
} flight_controller_t;

typedef struct {
    // Body frame: X forward, Y left, Z up. Rates follow the right-hand rule.
    float accel_g[3];
    float gyro_dps[3];
    float dt_s;
    bool imu_ok;
    bool pilot_link_ok;
    bool pilot_arm;
    uint16_t throttle;   // 0..1000
    int16_t roll;        // -500..500
    int16_t pitch;
    int16_t yaw;
    bool telemetry_fresh;
    uint8_t fpga_status;
} flight_control_input_t;

typedef struct {
    uint8_t flags;
    uint16_t motor[4];  // 0..1023, ordered FL, FR, RR, RL
} flight_control_output_t;

void flight_controller_init(flight_controller_t *controller);
void flight_controller_disarm(flight_controller_t *controller);
void flight_controller_step(flight_controller_t *controller,
                            const flight_control_input_t *input,
                            flight_control_output_t *output);

// Returns the common correction scale, 1.0 when no correction is limited.
float flight_mix_motors(float throttle, float roll, float pitch, float yaw,
                       uint16_t motor[4]);

#endif

#ifndef PID_CONFIG_H
#define PID_CONFIG_H

/*
 * Central PID & flight-tuning configuration for the ESP32-S3 direct-PWM quad-X.
 *
 * Motor order (viewed from above, X forward, Y left, Z up):
 *   M1 (GPIO4)  = Front-Left  (CCW / ACW)
 *   M2 (GPIO5)  = Front-Right (CW)
 *   M3 (GPIO15) = Rear-Right  (CCW / ACW)
 *   M4 (GPIO7)  = Rear-Left   (CW)
 *
 * Start conservative on a tethered / hand-held test rig with props properly
 * balanced and mounted. Tune Roll & Pitch P first (with I=0, D=0), then D, then I.
 */

/* Inner rate-loop PID gains (units: PWM counts [0..1023] per deg/s). */
#define PID_ROLL_KP              1.20f
#define PID_ROLL_KI              0.80f
#define PID_ROLL_KD              0.004f
#define PID_ROLL_I_LIMIT         100.0f
#define PID_ROLL_OUT_LIMIT       200.0f

#define PID_PITCH_KP             1.20f
#define PID_PITCH_KI             0.80f
#define PID_PITCH_KD             0.004f
#define PID_PITCH_I_LIMIT        100.0f
#define PID_PITCH_OUT_LIMIT      200.0f

#define PID_YAW_KP               0.80f
#define PID_YAW_KI               0.30f
#define PID_YAW_KD               0.000f
#define PID_YAW_I_LIMIT          60.0f
#define PID_YAW_OUT_LIMIT        120.0f

/* Outer angle-loop (self-level) settings. */
#define PID_ANGLE_KP             4.0f    /* deg/s target per deg error */
#define PID_MAX_TILT_DEG         30.0f   /* full stick tilt command */
#define PID_MAX_RATE_DPS         180.0f  /* max roll/pitch rate target */
#define PID_MAX_YAW_RATE_DPS     120.0f  /* max yaw rate target */

/* Complementary attitude filter & derivative low-pass time constants (seconds). */
#define PID_ATTITUDE_TAU_S       0.10f
#define PID_DERIVATIVE_TAU_S     0.025f

/*
 * IMU mounting orientation relative to body frame (X forward, Y left, Z up):
 *   PID_IMU_NORMAL         : chip facing UP,   X forward  -> ( +x, +y, +z)
 *   PID_IMU_UPSIDE_DOWN_X  : flipped over X,   X forward  -> ( +x, -y, -z)
 *   PID_IMU_UPSIDE_DOWN_Y  : flipped over Y,   X backward -> ( -x, +y, -z)
 */
#define PID_IMU_NORMAL           0
#define PID_IMU_UPSIDE_DOWN_X    1
#define PID_IMU_UPSIDE_DOWN_Y    2
#define PID_IMU_ORIENTATION      PID_IMU_NORMAL

/* Safety limits. */
#define PID_ARM_MAX_TILT_DEG     15.0f   /* refuse to arm beyond this tilt */
#define PID_MAX_VALID_TILT_DEG   75.0f   /* disarm if inverted / singular */
#define PID_MAX_DUTY             1023.0f /* 10-bit LEDC PWM */
#define PID_MIN_SPIN_DUTY        0.0f    /* optional idle spin when armed & throttle > 0 */

#endif /* PID_CONFIG_H */

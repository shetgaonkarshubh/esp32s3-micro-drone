#include "madgwick.h"

#include <math.h>

#define DEG_TO_RAD 0.017453292519943295f
#define RAD_TO_DEG 57.295779513082320876f

static float inv_sqrt(float x)
{
    return 1.0f / sqrtf(x);
}

void madgwick_init(madgwick_t *ahrs, float beta)
{
    ahrs->q0 = 1.0f;
    ahrs->q1 = 0.0f;
    ahrs->q2 = 0.0f;
    ahrs->q3 = 0.0f;
    ahrs->beta = (beta > 0.0f && isfinite(beta)) ? beta : 0.08f;
    ahrs->initialized = false;
}

void madgwick_reset(madgwick_t *ahrs)
{
    madgwick_init(ahrs, ahrs->beta);
}

void madgwick_init_from_accel(madgwick_t *ahrs, float ax, float ay, float az)
{
    const float roll = atan2f(ay, az);
    const float pitch = atan2f(-ax, sqrtf(ay * ay + az * az));

    const float cr = cosf(roll * 0.5f);
    const float sr = sinf(roll * 0.5f);
    const float cp = cosf(pitch * 0.5f);
    const float sp = sinf(pitch * 0.5f);

    /* Yaw initialized to 0 */
    ahrs->q0 = cr * cp;
    ahrs->q1 = sr * cp;
    ahrs->q2 = cr * sp;
    ahrs->q3 = -sr * sp;
    ahrs->initialized = true;
}

void madgwick_update_imu(madgwick_t *ahrs,
                         float gx_dps, float gy_dps, float gz_dps,
                         float ax_g, float ay_g, float az_g,
                         float dt_s)
{
    if (!isfinite(dt_s) || dt_s <= 0.0f || dt_s > 0.05f) {
        return;
    }

    const float gx = gx_dps * DEG_TO_RAD;
    const float gy = gy_dps * DEG_TO_RAD;
    const float gz = gz_dps * DEG_TO_RAD;

    float q0 = ahrs->q0;
    float q1 = ahrs->q1;
    float q2 = ahrs->q2;
    float q3 = ahrs->q3;

    /* Quaternion derivative from gyroscope */
    float qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
    float qDot2 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy);
    float qDot3 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx);
    float qDot4 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx);

    /* Compute feedback only if accelerometer magnitude is valid (~1g ± 20%). */
    const float a_norm_sq = ax_g * ax_g + ay_g * ay_g + az_g * az_g;
    if (a_norm_sq > 0.64f && a_norm_sq < 1.44f && isfinite(a_norm_sq)) {
        const float recip_norm = inv_sqrt(a_norm_sq);
        const float ax = ax_g * recip_norm;
        const float ay = ay_g * recip_norm;
        const float az = az_g * recip_norm;

        const float _2q0 = 2.0f * q0;
        const float _2q1 = 2.0f * q1;
        const float _2q2 = 2.0f * q2;
        const float _2q3 = 2.0f * q3;
        const float _4q0 = 4.0f * q0;
        const float _4q1 = 4.0f * q1;
        const float _4q2 = 4.0f * q2;
        const float _8q1 = 8.0f * q1;
        const float _8q2 = 8.0f * q2;
        const float q0q0 = q0 * q0;
        const float q1q1 = q1 * q1;
        const float q2q2 = q2 * q2;
        const float q3q3 = q3 * q3;

        /* Gradient descent corrective step (Madgwick 2010, eq. 25/26). */
        float s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
        float s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
        float s2 = 4.0f * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
        float s3 = 4.0f * q1q1 * q3 - _2q1 * ax + 4.0f * q2q2 * q3 - _2q2 * ay;

        const float s_norm_sq = s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3;
        if (s_norm_sq > 1e-12f && isfinite(s_norm_sq)) {
            const float s_recip = inv_sqrt(s_norm_sq);
            s0 *= s_recip;
            s1 *= s_recip;
            s2 *= s_recip;
            s3 *= s_recip;

            qDot1 -= ahrs->beta * s0;
            qDot2 -= ahrs->beta * s1;
            qDot3 -= ahrs->beta * s2;
            qDot4 -= ahrs->beta * s3;
        }
    }

    /* Integrate rate of change */
    q0 += qDot1 * dt_s;
    q1 += qDot2 * dt_s;
    q2 += qDot3 * dt_s;
    q3 += qDot4 * dt_s;

    /* Normalize quaternion */
    const float q_norm_sq = q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3;
    if (q_norm_sq > 1e-12f && isfinite(q_norm_sq)) {
        const float q_recip = inv_sqrt(q_norm_sq);
        ahrs->q0 = q0 * q_recip;
        ahrs->q1 = q1 * q_recip;
        ahrs->q2 = q2 * q_recip;
        ahrs->q3 = q3 * q_recip;
    }
}

void madgwick_get_euler_deg(const madgwick_t *ahrs,
                            float *roll_deg, float *pitch_deg, float *yaw_deg)
{
    const float q0 = ahrs->q0;
    const float q1 = ahrs->q1;
    const float q2 = ahrs->q2;
    const float q3 = ahrs->q3;

    if (roll_deg != NULL) {
        const float sinr_cosp = 2.0f * (q0 * q1 + q2 * q3);
        const float cosr_cosp = 1.0f - 2.0f * (q1 * q1 + q2 * q2);
        *roll_deg = atan2f(sinr_cosp, cosr_cosp) * RAD_TO_DEG;
    }
    if (pitch_deg != NULL) {
        float sinp = 2.0f * (q0 * q2 - q3 * q1);
        if (sinp > 1.0f) sinp = 1.0f;
        if (sinp < -1.0f) sinp = -1.0f;
        *pitch_deg = asinf(sinp) * RAD_TO_DEG;
    }
    if (yaw_deg != NULL) {
        const float siny_cosp = 2.0f * (q0 * q3 + q1 * q2);
        const float cosy_cosp = 1.0f - 2.0f * (q2 * q2 + q3 * q3);
        *yaw_deg = atan2f(siny_cosp, cosy_cosp) * RAD_TO_DEG;
    }
}

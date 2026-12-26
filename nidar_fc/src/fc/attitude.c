/* ============================================================================
 * attitude.c - Complementary filter estimating Roll, Pitch, and Yaw angles.
 * Combines fast gyro integration (98%) with gravity-referenced accelerometer
 * angles (2%) to stay responsive without drifting over time.
 * ============================================================================ */

#include "attitude.h"
#include "../config.h"

#define RAD_TO_DEG 57.2957795f
#define PI_F       3.14159265f
#define HALF_PI_F  1.57079633f

/* Fast Newton-Raphson sqrtf (no libm bloat on bare-metal RV32IM) */
static float fast_sqrtf(float x) {
    if (x <= 0.0f) return 0.0f;
    float g = x;
    if (g > 1.0f) g = x * 0.5f;
    for (int i = 0; i < 6; i++) {
        g = 0.5f * (g + x / g);
    }
    return g;
}

/* Compact atan2f approximation (max error ~0.07 deg) */
static float fast_atan2f(float y, float x) {
    float abs_y = (y < 0.0f) ? -y : y;
    float abs_x = (x < 0.0f) ? -x : x;
    float r, angle;

    if (abs_x < 1e-6f && abs_y < 1e-6f) return 0.0f;

    if (abs_x >= abs_y) {
        r = y / x;
        float r2 = r * r;
        angle = r * (0.97239411f - 0.19194795f * r2);
        if (x < 0.0f) {
            angle += (y >= 0.0f) ? PI_F : -PI_F;
        }
    } else {
        r = x / y;
        float r2 = r * r;
        float a = r * (0.97239411f - 0.19194795f * r2);
        angle = ((y >= 0.0f) ? HALF_PI_F : -HALF_PI_F) - a;
    }
    return angle;
}

void attitude_init(attitude_t *att) {
    att->roll_deg = 0.0f;
    att->pitch_deg = 0.0f;
    att->yaw_deg = 0.0f;
}

void attitude_update(attitude_t *att,
                     float gx_dps, float gy_dps, float gz_dps,
                     float ax_g,   float ay_g,   float az_g,
                     float dt_s) {
    /* Integrate gyro rates */
    float roll_gyro  = att->roll_deg  + gx_dps * dt_s;
    float pitch_gyro = att->pitch_deg + gy_dps * dt_s;
    att->yaw_deg += gz_dps * dt_s;

    /* Guard accel correction against free-fall / heavy vibration spikes (0.7g..1.5g) */
    float mag_sq = ax_g * ax_g + ay_g * ay_g + az_g * az_g;
    if (mag_sq > 0.49f && mag_sq < 2.25f) {
        float denom_r = fast_sqrtf(ax_g * ax_g + az_g * az_g);
        float denom_p = fast_sqrtf(ay_g * ay_g + az_g * az_g);
        float roll_acc  = fast_atan2f(ay_g, denom_r) * RAD_TO_DEG;
        float pitch_acc = fast_atan2f(-ax_g, denom_p) * RAD_TO_DEG;

        /* Blend: CF_ALPHA * fast gyro + (1 - CF_ALPHA) * drift-free accelerometer */
        att->roll_deg  = CF_ALPHA * roll_gyro  + (1.0f - CF_ALPHA) * roll_acc;
        att->pitch_deg = CF_ALPHA * pitch_gyro + (1.0f - CF_ALPHA) * pitch_acc;
    } else {
        att->roll_deg  = roll_gyro;
        att->pitch_deg = pitch_gyro;
    }
}

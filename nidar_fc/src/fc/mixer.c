/* ============================================================================
 * mixer.c - Quad-X motor mixer converting Throttle + Roll/Pitch/Yaw PID
 * commands into 4 ESC pulse widths (us). Enforces disarmed motor cutoff,
 * desaturates near the throttle cap, and clamps to safe 25A ESC limits.
 * ============================================================================ */

#include "mixer.h"
#include "../config.h"

void mixer_quad_x(uint8_t armed,
                  uint16_t thr_us,
                  float roll_cmd,
                  float pitch_cmd,
                  float yaw_cmd,
                  motor_outputs_t *out) {
    if (!armed) {
        /* Hard safety gate: always output 1100 us (stop) when disarmed */
        out->m[0] = ESC_MIN_US;
        out->m[1] = ESC_MIN_US;
        out->m[2] = ESC_MIN_US;
        out->m[3] = ESC_MIN_US;
        return;
    }

    float base = (float)thr_us;
    if (base < (float)ESC_IDLE_US) base = (float)ESC_IDLE_US;
    if (base > (float)ESC_SOFT_CAP_US) base = (float)ESC_SOFT_CAP_US;

    /* Standard Quad-X layout (top view, nose UP):
     *   M4 (CW)  \   /  M1 (CCW)
     *             [X]
     *   M3 (CCW) /   \  M2 (CW)
     */
    float raw[4];
    raw[0] = base - roll_cmd + pitch_cmd + yaw_cmd; /* M1: FR CCW */
    raw[1] = base - roll_cmd - pitch_cmd - yaw_cmd; /* M2: RR CW  */
    raw[2] = base + roll_cmd - pitch_cmd + yaw_cmd; /* M3: RL CCW */
    raw[3] = base + roll_cmd + pitch_cmd - yaw_cmd; /* M4: FL CW  */

    /* Desaturate to preserve roll/pitch/yaw balance near soft cap */
    float max_val = raw[0];
    for (int i = 1; i < 4; i++) {
        if (raw[i] > max_val) max_val = raw[i];
    }
    if (max_val > (float)ESC_SOFT_CAP_US) {
        float shift = max_val - (float)ESC_SOFT_CAP_US;
        for (int i = 0; i < 4; i++) raw[i] -= shift;
    }

    for (int i = 0; i < 4; i++) {
        if (raw[i] < (float)ESC_IDLE_US) raw[i] = (float)ESC_IDLE_US;
        if (raw[i] > (float)ESC_SOFT_CAP_US) raw[i] = (float)ESC_SOFT_CAP_US;
        out->m[i] = (uint16_t)(raw[i] + 0.5f);
    }
}

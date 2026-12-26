/* ============================================================================
 * althold.c - Barometric Altitude Hold PID controller.
 * Locks the current altitude & throttle when engaged, lets the mid-stick
 * throttle smoothly climb/descend (up to +/-1.5 m/s), and outputs a safe
 * clamped throttle pulse width for the Quad-X mixer.
 * ============================================================================ */

#include "althold.h"
#include "../config.h"

static float clampf(float x, float lo, float hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

void althold_init(althold_t *ah, float hover_thr_us, float kp, float ki, float kd) {
    ah->target_alt_m = 0.0f;
    ah->hover_thr_us = hover_thr_us;
    ah->integral = 0.0f;
    ah->kp = kp;
    ah->ki = ki;
    ah->kd = kd;
    ah->active = 0U;
}

void althold_engage(althold_t *ah, float current_alt_m, float current_thr_us) {
    ah->target_alt_m = current_alt_m;
    ah->hover_thr_us = clampf(current_thr_us, (float)ESC_IDLE_US, (float)ESC_SOFT_CAP_US);
    ah->integral = 0.0f;
    ah->active = 1U;
}

void althold_disengage(althold_t *ah) {
    ah->active = 0U;
    ah->integral = 0.0f;
}

/* rc_thr_norm_climb: -1..+1 around mid-stick (deadband applied by caller).
 * Non-zero values smoothly adjust target altitude at up to 1.5 m/s. */
uint16_t althold_update(althold_t *ah, float current_alt_m, float climb_mps,
                        float rc_thr_norm_climb, float dt_s) {
    if (!ah->active) return ESC_MIN_US;

    /* Deadbanded throttle stick around center moves target altitude smoothly */
    ah->target_alt_m += rc_thr_norm_climb * 1.5f * dt_s;
    if (ah->target_alt_m < 0.0f) ah->target_alt_m = 0.0f;      /* Never target below ground */
    if (ah->target_alt_m > 120.0f) ah->target_alt_m = 120.0f;  /* Safety ceiling (120 m) */

    /* P = altitude error, I = trim drift/battery sag, D = damp vertical speed */
    float err = ah->target_alt_m - current_alt_m;
    ah->integral = clampf(ah->integral + err * ah->ki * dt_s, -80.0f, 80.0f);
    float adj = ah->kp * err + ah->integral - ah->kd * climb_mps;
    float thr = clampf(ah->hover_thr_us + adj, (float)ESC_IDLE_US, (float)ESC_SOFT_CAP_US);
    return (uint16_t)(thr + 0.5f);
}

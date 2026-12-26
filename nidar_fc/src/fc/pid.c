/* ============================================================================
 * pid.c - Parallel PID controller with integral windup clamp and low-pass
 * filtered derivative term (reduces motor/propeller vibration kick on D).
 * ============================================================================ */

#include "pid.h"

static float clampf(float x, float lo, float hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

void pid_init(pid_t *p, float kp, float ki, float kd, float i_limit, float out_limit) {
    p->kp = kp;
    p->ki = ki;
    p->kd = kd;
    p->i_limit = i_limit;
    p->out_limit = out_limit;
    pid_reset(p);
}

void pid_reset(pid_t *p) {
    p->integral = 0.0f;
    p->prev_err = 0.0f;
    p->d_filtered = 0.0f;
}

float pid_update(pid_t *p, float setpoint, float meas, float dt_s) {
    if (dt_s <= 0.0f) return 0.0f;

    /* Error = desired rate minus measured gyro rate (deg/s) */
    float err = setpoint - meas;

    /* Integral with anti-windup clamp */
    p->integral = clampf(p->integral + err * dt_s * p->ki, -p->i_limit, p->i_limit);

    /* Filtered derivative to tame prop vibration noise */
    float d_raw = (err - p->prev_err) / dt_s;
    p->d_filtered = 0.8f * p->d_filtered + 0.2f * d_raw;
    p->prev_err = err;

    /* Combine P + I + D and clamp authority sent to motor mixer */
    float out = p->kp * err + p->integral + p->kd * p->d_filtered;
    return clampf(out, -p->out_limit, p->out_limit);
}

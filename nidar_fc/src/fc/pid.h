/* ============================================================================
 * pid.h - Data types and interface for reusable anti-windup PID controller.
 * Used independently for Roll, Pitch, and Yaw angular rate stabilization.
 * ============================================================================ */

#ifndef FC_PID_H
#define FC_PID_H

typedef struct {
    float kp;
    float ki;
    float kd;
    float i_limit;
    float out_limit;

    float integral;
    float prev_err;
    float d_filtered;
} pid_t;

void  pid_init(pid_t *p, float kp, float ki, float kd, float i_limit, float out_limit);
void  pid_reset(pid_t *p);
float pid_update(pid_t *p, float setpoint, float meas, float dt_s);

#endif /* FC_PID_H */

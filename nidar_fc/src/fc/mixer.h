/* ============================================================================
 * mixer.h - Interface for Quad-X motor mixing and arming safety gate.
 * ============================================================================ */

#ifndef FC_MIXER_H
#define FC_MIXER_H

#include <stdint.h>

typedef struct {
    uint16_t m[4]; /* M1(FR), M2(RR), M3(RL), M4(FL) pulse width in us */
} motor_outputs_t;

/* Quad-X mixer with arming gate, software throttle cap, and desaturation. */
void mixer_quad_x(uint8_t armed,
                  uint16_t thr_us,
                  float roll_cmd,
                  float pitch_cmd,
                  float yaw_cmd,
                  motor_outputs_t *out);

#endif /* FC_MIXER_H */

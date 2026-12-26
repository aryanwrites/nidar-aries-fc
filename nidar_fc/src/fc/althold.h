/* ============================================================================
 * althold.h - Data types and interface for barometric Altitude Hold controller.
 * Adjusts hover throttle around a locked altitude using BMP280 height/climb.
 * ============================================================================ */

#ifndef FC_ALTHOLD_H
#define FC_ALTHOLD_H

#include <stdint.h>

typedef struct {
    float target_alt_m;
    float hover_thr_us;
    float integral;
    float kp;
    float ki;
    float kd;
    uint8_t active;
} althold_t;

void     althold_init(althold_t *ah, float hover_thr_us, float kp, float ki, float kd);
void     althold_engage(althold_t *ah, float current_alt_m, float current_thr_us);
void     althold_disengage(althold_t *ah);
uint16_t althold_update(althold_t *ah, float current_alt_m, float climb_mps,
                        float rc_thr_norm_climb, float dt_s);

#endif /* FC_ALTHOLD_H */

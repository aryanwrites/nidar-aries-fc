/* ============================================================================
 * pwm.h - Interface for hardware PWM0-PWM3 ESC outputs (50 Hz, 1100-1900 us).
 * ============================================================================ */

#ifndef FC_PWM_H
#define FC_PWM_H

#include <stdint.h>

void pwm_esc_init(void);
void pwm_set_pulse_us(uint8_t ch, uint16_t pulse_us);
void pwm_set_all_us(uint16_t m0, uint16_t m1, uint16_t m2, uint16_t m3);

#endif /* FC_PWM_H */

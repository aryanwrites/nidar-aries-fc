/* ============================================================================
 * pwm.c - Hardware PWM driver for the 4 RD S-Series 25A ESCs on PWM0-PWM3.
 * Configures continuous 50 Hz (20 ms) pulses where 100 timer ticks = 1 us.
 * Always initializes all 4 channels to ESC_MIN_US (1100 us, stopped) on boot.
 * ============================================================================ */

#include "pwm.h"
#include "../config.h"
#include "../platform.h"

/* Register offsets verified from vega-bsp pwm.h / Servo.h:
 *   F_CPU = 100 MHz -> 100 ticks per microsecond
 *   50 Hz period = 20,000 us = 2,000,000 ticks
 */
#define PWMC_N_CR      0x00UL
#define PWMC_N_PR      0x08UL
#define PWMC_N_ON_OFF  0x0CUL

#define PWM_CR_CONTINUOUS (2U)
#define PWM_CR_LEFT_ALIGN (0U << 2)
#define PWM_CR_INT_DIS    (0U << 4)
#define PWM_CR_OPC_LOW    (0U << 5)
#define PWM_CR_RC_5       (5U << 6)
#define PWM_CR_VAL        (PWM_CR_CONTINUOUS | PWM_CR_LEFT_ALIGN | PWM_CR_INT_DIS | PWM_CR_OPC_LOW | PWM_CR_RC_5)

#define TICKS_PER_US   100U
#define ESC_PERIOD_TICKS (ESC_PERIOD_US * TICKS_PER_US)

static uintptr_t pwm_ch_base(uint8_t ch) {
    return PWM0_BASE_ADDR + ((uintptr_t)(ch & 0x07U) * 0x10UL);
}

void pwm_set_pulse_us(uint8_t ch, uint16_t pulse_us) {
    /* Hardware safety clamp so invalid math can never send out-of-range pulses */
    if (pulse_us < ESC_MIN_US) pulse_us = ESC_MIN_US;
    if (pulse_us > ESC_MAX_US) pulse_us = ESC_MAX_US;
    uintptr_t base = pwm_ch_base(ch);
    REG32(base + PWMC_N_ON_OFF) = (uint32_t)pulse_us * TICKS_PER_US;  /* Convert us -> ticks */
    mem_fence();
}

void pwm_esc_init(void) {
    for (uint8_t ch = 0; ch < 4U; ch++) {
        uintptr_t base = pwm_ch_base(ch);
        REG32(base + PWMC_N_PR)     = ESC_PERIOD_TICKS;               /* 20 ms period (50 Hz) */
        REG32(base + PWMC_N_ON_OFF) = (uint32_t)ESC_MIN_US * TICKS_PER_US; /* Safe 1100 us idle */
        REG32(base + PWMC_N_CR)     = PWM_CR_VAL;                     /* Continuous left-aligned */
    }
    mem_fence();
    /* Enable global PWM output across all channels */
    REG32(PWMC_GCR_ADDR) = REG32(PWMC_GCR_ADDR) | 0x01U;
    mem_fence();
}

void pwm_set_all_us(uint16_t m0, uint16_t m1, uint16_t m2, uint16_t m3) {
    pwm_set_pulse_us(MOTOR_CH_M1_FR, m0);
    pwm_set_pulse_us(MOTOR_CH_M2_RR, m1);
    pwm_set_pulse_us(MOTOR_CH_M3_RL, m2);
    pwm_set_pulse_us(MOTOR_CH_M4_FL, m3);
}

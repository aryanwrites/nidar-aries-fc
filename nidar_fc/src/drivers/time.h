/* ============================================================================
 * time.h - Microsecond clock and blocking delay helpers using RISC-V mcycle.
 * ============================================================================ */

#ifndef FC_TIME_H
#define FC_TIME_H

#include <stdint.h>

uint32_t time_cycles(void);
uint32_t time_micros(void);
void time_delay_us(uint32_t us);
void time_delay_ms(uint32_t ms);

#endif /* FC_TIME_H */

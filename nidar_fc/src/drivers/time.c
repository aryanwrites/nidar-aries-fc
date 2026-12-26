/* ============================================================================
 * time.c - Precision timing using the CPU's 64-bit cycle counter (mcycle/h).
 * At ~100 MHz, 100 clock cycles = 1 microsecond. Drives the 250 Hz loop
 * scheduler, dt_s integration, RC failsafe timeout, and sensor delays.
 * ============================================================================ */

#include "time.h"

#define CYCLES_PER_US 100U

/* Reads lower 32 bits of the hardware cycle counter */
uint32_t time_cycles(void) {
    uint32_t c;
    __asm__ __volatile__("csrr %0, mcycle" : "=r"(c));
    return c;
}

/* Safely reads 64-bit cycle count (re-reads if upper half rolls over mid-read)
 * and divides by 100 to return monotonic microseconds (~71 min before wrap). */
uint32_t time_micros(void) {
    uint32_t hi1, lo, hi2;
    do {
        __asm__ __volatile__("csrr %0, mcycleh" : "=r"(hi1));
        __asm__ __volatile__("csrr %0, mcycle"  : "=r"(lo));
        __asm__ __volatile__("csrr %0, mcycleh" : "=r"(hi2));
    } while (hi1 != hi2);

    uint64_t total = ((uint64_t)hi1 << 32) | (uint64_t)lo;
    return (uint32_t)(total / CYCLES_PER_US);
}

void time_delay_us(uint32_t us) {
    uint32_t start = time_cycles();
    uint32_t target = us * CYCLES_PER_US;
    while ((uint32_t)(time_cycles() - start) < target) {
    }
}

void time_delay_ms(uint32_t ms) {
    while (ms--) {
        time_delay_us(1000U);
    }
}

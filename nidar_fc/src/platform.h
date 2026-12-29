/* ============================================================================
 * platform.h - Memory-mapped hardware register map for C-DAC THEJAS32 SoC.
 * All peripheral base addresses were verified against C-DAC's vega-bsp.
 * Provides REG8/16/32 volatile accessors and a RISC-V memory fence helper.
 * ============================================================================ */

#ifndef FC_PLATFORM_H
#define FC_PLATFORM_H

#include <stdint.h>

/* C-DAC THEJAS32 (VEGA ET1031, RV32IM @ ~100 MHz) peripheral base addresses */
#define F_CPU            100000000UL

#define GPIO0_BASE_ADDR  0x10080000UL  /* Digital pins 0-15 */
#define GPIO1_BASE_ADDR  0x10180000UL  /* Digital pins 16-31 (incl. RGB LED on 22-24) */

#define UART0_BASE_ADDR  0x10000100UL  /* USB-C CP2102N serial (MAVLink) */
#define UART1_BASE_ADDR  0x10000200UL  /* Header TX1/RX1 (RC RX: SBUS/iBUS) */
#define UART2_BASE_ADDR  0x10000300UL  /* Header TX2/RX2 (GPS NMEA) */

#define IIC0_BASE_ADDR   0x10000800UL  /* Primary I2C bus (SDA0/SCL0) */
#define IIC1_BASE_ADDR   0x10000900UL  /* Secondary I2C bus (SDA1/SCL1) */
#define IIC_ADC_ADDR     0x10001000UL  /* Internal I2C bus for onboard ADC */

#define PWM0_BASE_ADDR   0x10400000UL  /* PWM0-PWM7 spaced 0x10 bytes apart */
#define PWMC_GCR_ADDR    (PWM0_BASE_ADDR + 0x80UL)  /* Global PWM enable register */

/* Volatile pointers stop the compiler from optimizing away hardware reads/writes */
#define REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))
#define REG16(addr) (*(volatile uint16_t *)(uintptr_t)(addr))
#define REG8(addr)  (*(volatile uint8_t  *)(uintptr_t)(addr))

/* Ensures prior memory/register writes complete before following operations */
static inline void mem_fence(void) {
    __asm__ __volatile__("fence");
}

#endif /* FC_PLATFORM_H */

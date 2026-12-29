/* ============================================================================
 * uart.c - Polling 16550-style UART driver for UART0, UART1, and UART2.
 * Supports non-blocking byte reads (important so the 250 Hz loop never stalls)
 * and timeout-protected byte writes, plus tiny number-printing helpers.
 * ============================================================================ */

#include "uart.h"
#include "../platform.h"

#define UART_REG_DR      0x00UL
#define UART_REG_IE      0x04UL
#define UART_REG_IIR_FCR 0x08UL
#define UART_REG_LCR     0x0CUL
#define UART_REG_LSR     0x14UL

#define UART_LSR_DR      (1U << 0)
#define UART_LSR_THRE    (1U << 5)

static uintptr_t uart_base(uint8_t id) {
    if (id == 1) return UART1_BASE_ADDR;
    if (id == 2) return UART2_BASE_ADDR;
    return UART0_BASE_ADDR;
}

static void uart_init_lcr(uint8_t id, uint32_t baud, uint8_t lcr) {
    uintptr_t base = uart_base(id);
    uint32_t divisor = F_CPU / (baud * 16UL);  /* Standard 16x oversampling baud formula */

    REG32(base + UART_REG_LCR)     = 0x80U | lcr;           /* Enable divisor latch (DLAB = 1) */
    REG32(base + UART_REG_DR)      = divisor & 0xFFU;       /* Low byte of baud divisor */
    REG32(base + UART_REG_IE)      = (divisor >> 8) & 0xFFU;/* High byte of baud divisor */
    REG32(base + UART_REG_LCR)     = lcr;                   /* Frame format, DLAB = 0 */
    REG32(base + UART_REG_IE)      = 0x00U;                 /* Disable UART interrupts (polling) */
    REG32(base + UART_REG_IIR_FCR) = 0x00U;
    mem_fence();
}

void uart_init(uint8_t id, uint32_t baud) {
    uart_init_lcr(id, baud, 0x03U); /* 8N1 */
}

void uart_init_8e2(uint8_t id, uint32_t baud) {
    /* 8 data bits (0x03) | 2 stop bits (0x04) | parity enable (0x08) | even parity (0x10) */
    uart_init_lcr(id, baud, 0x1FU); /* 8E2 (SBUS) */
}

/* Non-blocking RX: returns 0..255 if a byte arrived, or -1 if buffer is empty */
int uart_read_byte(uint8_t id) {
    uintptr_t base = uart_base(id);
    if ((REG32(base + UART_REG_LSR) & UART_LSR_DR) == 0U) {
        return -1;
    }
    return (int)(REG32(base + UART_REG_DR) & 0xFFU);
}

/* Sends one byte, giving up after timeout so a stalled TX line can't lock the CPU */
void uart_putc(uint8_t id, char c) {
    uintptr_t base = uart_base(id);
    uint32_t tries = 50000U;
    while (((REG32(base + UART_REG_LSR) & UART_LSR_THRE) == 0U) && --tries) {
    }
    if (tries == 0U) {
        return;
    }
    REG32(base + UART_REG_DR) = (uint32_t)(uint8_t)c;
}

void uart_puts(uint8_t id, const char *s) {
    while (*s) {
        uart_putc(id, *s++);
    }
}

void uart_print_uint(uint8_t id, uint32_t val) {
    char buf[12];
    int i = 0;
    if (val == 0U) {
        uart_putc(id, '0');
        return;
    }
    while (val > 0U && i < 11) {
        buf[i++] = (char)('0' + (val % 10U));
        val /= 10U;
    }
    while (i > 0) {
        uart_putc(id, buf[--i]);
    }
}

void uart_print_int(uint8_t id, int32_t val) {
    if (val < 0) {
        uart_putc(id, '-');
        uart_print_uint(id, (uint32_t)(-val));
    } else {
        uart_print_uint(id, (uint32_t)val);
    }
}

void uart_print_hex8(uint8_t id, uint8_t val) {
    static const char hex[] = "0123456789ABCDEF";
    uart_putc(id, hex[(val >> 4) & 0x0FU]);
    uart_putc(id, hex[val & 0x0FU]);
}

/* Prints float with 1 decimal place (avoids pulling in printf/sprintf) */
void uart_print_float2(uint8_t id, float val) {
    if (val < 0.0f) {
        uart_putc(id, '-');
        val = -val;
    } else {
        uart_putc(id, '+');
    }
    int32_t scaled = (int32_t)(val * 10.0f + 0.5f);
    uart_print_uint(id, (uint32_t)(scaled / 10));
    uart_putc(id, '.');
    uart_putc(id, (char)('0' + (scaled % 10)));
}

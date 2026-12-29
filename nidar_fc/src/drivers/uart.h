/* ============================================================================
 * uart.h - Interface for THEJAS32 serial ports (UART0, UART1, UART2).
 * Used for MAVLink telemetry (UART0), RC RX (UART1: SBUS/iBUS), and GPS (UART2).
 * ============================================================================ */

#ifndef FC_UART_H
#define FC_UART_H

#include <stdint.h>

void uart_init(uint8_t id, uint32_t baud);     /* 8N1 */
void uart_init_8e2(uint8_t id, uint32_t baud); /* 8E2 (SBUS) */
int  uart_read_byte(uint8_t id); /* returns 0..255 or -1 if empty */
void uart_putc(uint8_t id, char c);
void uart_puts(uint8_t id, const char *s);
void uart_print_int(uint8_t id, int32_t val);
void uart_print_uint(uint8_t id, uint32_t val);
void uart_print_hex8(uint8_t id, uint8_t val);
void uart_print_float2(uint8_t id, float val);

#endif /* FC_UART_H */

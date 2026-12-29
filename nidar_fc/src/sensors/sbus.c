/* ============================================================================
 * sbus.c - Non-blocking SBUS protocol decoder (100000 8E2 on UART1 RX).
 * Compatible with REC BT-101 (Recnaile 8-ch 867.5 MHz LoRa) SBUS output.
 * NOTE: Standard SBUS is inverted UART logic (idle LOW). THEJAS32 UARTs have
 * no software RX inversion, so use an external inverter if the receiver idles
 * LOW (e.g., NPN transistor + 2 resistors or 74HC14 gate).
 *
 * Frame (25 bytes):
 *   [0]      0x0F header
 *   [1..22]  16 channels x 11 bits, little-endian packed (raw ~172..1811)
 *   [23]     flags (bit 2 = frame_lost, bit 3 = failsafe)
 *   [24]     footer (0x00 for SBUS, or low nibble 0x04 for SBUS2)
 * ============================================================================ */

#include "sbus.h"
#include "../config.h"
#include "../drivers/uart.h"

#define SBUS_RAW_MIN    172U
#define SBUS_RAW_MAX    1811U
#define SBUS_RAW_SPAN   (SBUS_RAW_MAX - SBUS_RAW_MIN) /* 1639 */
#define SBUS_GAP_US     3000U /* Idle gap between frames to resync cleanly */

void sbus_init(sbus_t *rx, uint8_t uart_id) {
    rx->uart_id = uart_id;
    rx->idx = 0U;
    rx->has_frame = 0U;
    rx->frame_lost = 0U;
    rx->failsafe = 0U;
    rx->last_byte_us = 0U;
    rx->last_frame_us = 0U;
    rx->good_frames = 0U;
    rx->bad_frames = 0U;

    for (uint8_t i = 0; i < SBUS_MAX_CHANNELS; i++) {
        rx->ch[i] = 1500U;
    }
    /* Safe defaults: throttle low, arm switch low */
    rx->ch[2] = 1000U;
    rx->ch[RC_ARM_SWITCH_CH] = 1000U;
}

static uint16_t sbus_raw_to_us(uint16_t raw) {
    if (raw <= SBUS_RAW_MIN) return 1000U;
    if (raw >= SBUS_RAW_MAX) return 2000U;
    return (uint16_t)(1000U + ((((uint32_t)(raw - SBUS_RAW_MIN) * 1000U) + (SBUS_RAW_SPAN / 2U)) / SBUS_RAW_SPAN));
}

static uint8_t sbus_footer_valid(uint8_t footer) {
    return (footer == 0x00U || (footer & 0x0FU) == 0x04U) ? 1U : 0U;
}

void sbus_poll(sbus_t *rx, uint32_t now_us) {
    int raw;
    while ((raw = uart_read_byte(rx->uart_id)) >= 0) {
        uint8_t b = (uint8_t)raw;

        /* Resync on inter-frame idle gap so mid-stream 0x0F bytes cannot lock us out */
        if (rx->idx > 0U && (uint32_t)(now_us - rx->last_byte_us) > SBUS_GAP_US) {
            rx->idx = 0U;
        }
        rx->last_byte_us = now_us;

        if (rx->idx == 0U) {
            if (b == SBUS_HEADER) {
                rx->buf[rx->idx++] = b;
            }
            continue;
        }

        rx->buf[rx->idx++] = b;
        if (rx->idx == SBUS_FRAME_LEN) {
            rx->idx = 0U;

            if (!sbus_footer_valid(rx->buf[24])) {
                rx->bad_frames++;
                continue;
            }

            const uint8_t *d = rx->buf;
            uint8_t flags = d[23];
            rx->frame_lost = (flags & SBUS_FLAG_FRAME_LOST) ? 1U : 0U;
            rx->failsafe   = (flags & SBUS_FLAG_FAILSAFE)   ? 1U : 0U;

            if (rx->failsafe) {
                rx->bad_frames++;
                continue;
            }

            /* Unpack 16 x 11-bit channels from bytes 1..22 */
            uint16_t ch_raw[SBUS_MAX_CHANNELS];
            ch_raw[0]  = (uint16_t)(((uint32_t)d[1]       | ((uint32_t)d[2]  << 8))                               ) & 0x07FFU;
            ch_raw[1]  = (uint16_t)(((uint32_t)d[2]  >> 3 | ((uint32_t)d[3]  << 5))                               ) & 0x07FFU;
            ch_raw[2]  = (uint16_t)(((uint32_t)d[3]  >> 6 | ((uint32_t)d[4]  << 2) | ((uint32_t)d[5]  << 10))     ) & 0x07FFU;
            ch_raw[3]  = (uint16_t)(((uint32_t)d[5]  >> 1 | ((uint32_t)d[6]  << 7))                               ) & 0x07FFU;
            ch_raw[4]  = (uint16_t)(((uint32_t)d[6]  >> 4 | ((uint32_t)d[7]  << 4))                               ) & 0x07FFU;
            ch_raw[5]  = (uint16_t)(((uint32_t)d[7]  >> 7 | ((uint32_t)d[8]  << 1) | ((uint32_t)d[9]  << 9))      ) & 0x07FFU;
            ch_raw[6]  = (uint16_t)(((uint32_t)d[9]  >> 2 | ((uint32_t)d[10] << 6))                               ) & 0x07FFU;
            ch_raw[7]  = (uint16_t)(((uint32_t)d[10] >> 5 | ((uint32_t)d[11] << 3))                               ) & 0x07FFU;
            ch_raw[8]  = (uint16_t)(((uint32_t)d[12]      | ((uint32_t)d[13] << 8))                               ) & 0x07FFU;
            ch_raw[9]  = (uint16_t)(((uint32_t)d[13] >> 3 | ((uint32_t)d[14] << 5))                               ) & 0x07FFU;
            ch_raw[10] = (uint16_t)(((uint32_t)d[14] >> 6 | ((uint32_t)d[15] << 2) | ((uint32_t)d[16] << 10))     ) & 0x07FFU;
            ch_raw[11] = (uint16_t)(((uint32_t)d[16] >> 1 | ((uint32_t)d[17] << 7))                               ) & 0x07FFU;
            ch_raw[12] = (uint16_t)(((uint32_t)d[17] >> 4 | ((uint32_t)d[18] << 4))                               ) & 0x07FFU;
            ch_raw[13] = (uint16_t)(((uint32_t)d[18] >> 7 | ((uint32_t)d[19] << 1) | ((uint32_t)d[20] << 9))      ) & 0x07FFU;
            ch_raw[14] = (uint16_t)(((uint32_t)d[20] >> 2 | ((uint32_t)d[21] << 6))                               ) & 0x07FFU;
            ch_raw[15] = (uint16_t)(((uint32_t)d[21] >> 5 | ((uint32_t)d[22] << 3))                               ) & 0x07FFU;

            for (uint8_t c = 0; c < SBUS_MAX_CHANNELS; c++) {
                rx->ch[c] = sbus_raw_to_us(ch_raw[c]);
            }

            rx->has_frame = 1U;
            if (!rx->frame_lost) {
                rx->last_frame_us = now_us;  /* Reset failsafe watchdog on healthy frame */
            }
            rx->good_frames++;
        }
    }
}

uint8_t sbus_is_connected(const sbus_t *rx, uint32_t now_us) {
    if (!rx->has_frame || rx->failsafe) return 0U;
    return ((uint32_t)(now_us - rx->last_frame_us) < RC_TIMEOUT_US) ? 1U : 0U;
}

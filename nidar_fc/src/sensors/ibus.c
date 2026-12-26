/* ============================================================================
 * ibus.c - Non-blocking FlySky iBUS protocol decoder (115200 8N1 on UART1 RX).
 * Synchronizes on header bytes 0x20 0x40, checks the 16-bit checksum across
 * each 32-byte packet, updates 14 channels, and tracks last good frame time
 * for the 0.5 s RC-loss failsafe.
 * ============================================================================ */

#include "ibus.h"
#include "../config.h"
#include "../drivers/uart.h"

void ibus_init(ibus_t *rx, uint8_t uart_id) {
    rx->uart_id = uart_id;
    rx->idx = 0U;
    rx->has_frame = 0U;
    rx->last_frame_us = 0U;
    rx->good_frames = 0U;
    rx->bad_frames = 0U;

    for (uint8_t i = 0; i < IBUS_MAX_CHANNELS; i++) {
        rx->ch[i] = 1500U;
    }
    /* Safe defaults: throttle low, arm switch low */
    rx->ch[2] = 1000U;
    rx->ch[RC_ARM_SWITCH_CH] = 1000U;
}

static uint16_t clamp_us(uint16_t v) {
    if (v < 1000U) return 1000U;
    if (v > 2000U) return 2000U;
    return v;
}

/* Non-blocking FlySky iBUS parser:
 *   Frame: [0x20, 0x40, ch0_L, ch0_H, ..., ch13_L, ch13_H, chk_L, chk_H]
 *   Checksum: 0xFFFF - sum(bytes[0..29])
 */
void ibus_poll(ibus_t *rx, uint32_t now_us) {
    int raw;
    while ((raw = uart_read_byte(rx->uart_id)) >= 0) {
        uint8_t b = (uint8_t)raw;

        if (rx->idx == 0U) {
            if (b == 0x20U) {
                rx->buf[rx->idx++] = b;
            }
            continue;
        }
        if (rx->idx == 1U) {
            if (b == 0x40U) {
                rx->buf[rx->idx++] = b;
            } else {
                rx->idx = (b == 0x20U) ? 1U : 0U;
                if (rx->idx == 1U) rx->buf[0] = 0x20U;
            }
            continue;
        }

        rx->buf[rx->idx++] = b;
        if (rx->idx == IBUS_FRAME_LEN) {
            rx->idx = 0U;

            /* Verify checksum: 0xFFFF minus sum of the first 30 bytes */
            uint16_t sum = 0U;
            for (uint8_t i = 0; i < 30U; i++) {
                sum = (uint16_t)(sum + rx->buf[i]);
            }
            uint16_t expected = (uint16_t)(0xFFFFU - sum);
            uint16_t received = (uint16_t)((uint16_t)rx->buf[30] |
                                           ((uint16_t)rx->buf[31] << 8));

            if (expected == received) {
                /* Unpack 14 little-endian 16-bit channel pulse widths (us) */
                for (uint8_t c = 0; c < IBUS_MAX_CHANNELS; c++) {
                    uint8_t off = (uint8_t)(2U + (c * 2U));
                    uint16_t val = (uint16_t)((uint16_t)rx->buf[off] |
                                              ((uint16_t)rx->buf[off + 1U] << 8));
                    rx->ch[c] = clamp_us(val);
                }
                rx->has_frame = 1U;
                rx->last_frame_us = now_us;  /* Reset failsafe watchdog timer */
                rx->good_frames++;
            } else {
                rx->bad_frames++;
            }
        }
    }
}

uint8_t ibus_is_connected(const ibus_t *rx, uint32_t now_us) {
    if (!rx->has_frame) return 0U;
    return ((uint32_t)(now_us - rx->last_frame_us) < IBUS_TIMEOUT_US) ? 1U : 0U;
}

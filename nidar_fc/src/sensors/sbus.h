/* ============================================================================
 * sbus.h - Data types and interface for SBUS RC receiver (UART1 RX).
 * Used for REC BT-101 (Recnaile 8-ch 867.5 MHz LoRa RC radio) and other SBUS RX.
 * Decodes up to 16 channels (1000-2000 us) with frame-lost/failsafe flags.
 * ============================================================================ */

#ifndef FC_SBUS_H
#define FC_SBUS_H

#include <stdint.h>

#define SBUS_MAX_CHANNELS    16U
#define SBUS_FRAME_LEN       25U
#define SBUS_HEADER          0x0FU
#define SBUS_FLAG_FRAME_LOST 0x04U
#define SBUS_FLAG_FAILSAFE   0x08U

typedef struct {
    uint8_t  uart_id;
    uint8_t  buf[SBUS_FRAME_LEN];
    uint8_t  idx;
    uint8_t  has_frame;
    uint8_t  frame_lost;
    uint8_t  failsafe;
    uint32_t last_byte_us;
    uint32_t last_frame_us;
    uint32_t good_frames;
    uint32_t bad_frames;
    uint16_t ch[SBUS_MAX_CHANNELS];
} sbus_t;

void    sbus_init(sbus_t *rx, uint8_t uart_id);
void    sbus_poll(sbus_t *rx, uint32_t now_us);
uint8_t sbus_is_connected(const sbus_t *rx, uint32_t now_us);

#endif /* FC_SBUS_H */

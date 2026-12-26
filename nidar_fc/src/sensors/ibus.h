/* ============================================================================
 * ibus.h - Data types and interface for FlySky iBUS RC receiver (UART1 RX).
 * Decodes up to 14 stick/switch channels (1000-2000 us) with link timeout.
 * ============================================================================ */

#ifndef FC_IBUS_H
#define FC_IBUS_H

#include <stdint.h>

#define IBUS_MAX_CHANNELS 14U
#define IBUS_FRAME_LEN    32U

typedef struct {
    uint8_t  uart_id;
    uint8_t  buf[IBUS_FRAME_LEN];
    uint8_t  idx;
    uint8_t  has_frame;
    uint32_t last_frame_us;
    uint32_t good_frames;
    uint32_t bad_frames;
    uint16_t ch[IBUS_MAX_CHANNELS];
} ibus_t;

void ibus_init(ibus_t *rx, uint8_t uart_id);
void ibus_poll(ibus_t *rx, uint32_t now_us);
uint8_t ibus_is_connected(const ibus_t *rx, uint32_t now_us);

#endif /* FC_IBUS_H */

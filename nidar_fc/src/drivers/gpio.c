/* ============================================================================
 * gpio.c - Low-level driver for the ARIES v3 onboard RGB LED (GPI1 pins 22-24).
 * Configures the 3 pins as outputs and handles the board's active-LOW wiring
 * (writing 0 turns an LED channel ON; writing 1 turns it OFF).
 * ============================================================================ */

#include "gpio.h"
#include "../platform.h"

#define GPIO1_DIR_ADDR  (GPIO1_BASE_ADDR + 0x40000UL)  /* Direction register (1 = output) */

/* THEJAS32 uses address-masked GPIO writes: bit position is encoded in addr[17:2] */
static void gpio1_write_pin(uint8_t pin, uint8_t val) {
    uint16_t bit = (uint16_t)(1U << (pin - 16U));      /* Map pins 16-31 to bits 0-15 */
    uintptr_t data_addr = GPIO1_BASE_ADDR | ((uintptr_t)bit << 2);
    REG16(data_addr) = val ? bit : 0U;                 /* Write HIGH or LOW only to this pin */
    mem_fence();
}

void gpio_led_init(void) {
    uint16_t mask = (1U << (LED_GREEN_PIN - 16U)) |
                    (1U << (LED_BLUE_PIN  - 16U)) |
                    (1U << (LED_RED_PIN   - 16U));
    REG16(GPIO1_DIR_ADDR) |= mask;                     /* Set RGB pins as outputs */
    mem_fence();
    gpio_led_set_rgb(0, 0, 0);                         /* Start with all LEDs OFF */
}

/* r/g/b = 1 turns LED ON (inverted because hardware is active-LOW) */
void gpio_led_set_rgb(uint8_t r, uint8_t g, uint8_t b) {
    gpio1_write_pin(LED_RED_PIN,   r ? 0 : 1);
    gpio1_write_pin(LED_GREEN_PIN, g ? 0 : 1);
    gpio1_write_pin(LED_BLUE_PIN,  b ? 0 : 1);
}

/* ============================================================================
 * gpio.h - Interface for the ARIES v3 onboard RGB status LED (pins 22-24).
 * ============================================================================ */

#ifndef FC_GPIO_H
#define FC_GPIO_H

#include <stdint.h>

/* ARIES v3 onboard RGB LED (active-LOW on GPI1):
 *   Pin 22 (bit 6) = Green
 *   Pin 23 (bit 7) = Blue
 *   Pin 24 (bit 8) = Red
 */
#define LED_GREEN_PIN 22U
#define LED_BLUE_PIN  23U
#define LED_RED_PIN   24U

void gpio_led_init(void);
void gpio_led_set_rgb(uint8_t r, uint8_t g, uint8_t b);

#endif /* FC_GPIO_H */

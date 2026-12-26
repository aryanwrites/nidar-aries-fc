/* ============================================================================
 * bmp280.h - Data types and interface for BMP280/BME280 barometer driver.
 * Provides relative altitude (m) and vertical climb rate (m/s) for AltHold.
 * ============================================================================ */

#ifndef FC_BMP280_H
#define FC_BMP280_H

#include <stdint.h>

typedef struct {
    uint8_t bus;
    uint8_t addr;
    uint8_t chip_id;
    uint8_t healthy;

    /* Bosch factory calibration coefficients */
    uint16_t dig_T1;
    int16_t  dig_T2, dig_T3;
    uint16_t dig_P1;
    int16_t  dig_P2, dig_P3, dig_P4, dig_P5, dig_P6, dig_P7, dig_P8, dig_P9;
    int32_t  t_fine;

    float ground_pressure_pa;
    float pressure_pa;
    float temp_c;
    float rel_alt_m;      /* Altitude above arm/home ground pressure */
    float rel_alt_filt_m; /* Smoothed altitude (m) */
    float climb_mps;      /* Estimated vertical speed (m/s) */
} bmp280_t;

/* Auto-probes I2C1 and I2C0 at 0x76 and 0x77. Returns 0 on success. */
int bmp280_init(bmp280_t *baro);

/* Averages N readings to lock ground pressure (0.0 m reference). */
int bmp280_calibrate_ground(bmp280_t *baro, uint8_t samples);

/* Reads pressure + temperature and updates rel_alt_filt_m & climb_mps. */
int bmp280_read(bmp280_t *baro, float dt_s);

#endif /* FC_BMP280_H */

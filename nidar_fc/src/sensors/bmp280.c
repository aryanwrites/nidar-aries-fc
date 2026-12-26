/* ============================================================================
 * bmp280.c - I2C driver for BMP280/BME280 barometric pressure sensor.
 * Auto-probes I2C1/I2C0 at 0x76/0x77, reads Bosch factory calibration data,
 * applies 32-bit pressure compensation, and smooths altitude & climb rate.
 * ============================================================================ */

#include "bmp280.h"
#include "../config.h"
#include "../drivers/i2c.h"
#include "../drivers/time.h"

#define BMP280_REG_CHIP_ID   0xD0U
#define BMP280_REG_RESET     0xE0U
#define BMP280_REG_CTRL_MEAS 0xF4U
#define BMP280_REG_CONFIG    0xF5U
#define BMP280_REG_PRESS_MSB 0xF7U
#define BMP280_REG_CALIB00   0x88U

/* 0x58 = BMP280, 0x60 = BME280 (same P/T registers & compensation) */
static int probe_bmp(uint8_t bus, uint8_t addr, uint8_t *chip_id) {
    if (i2c_read_regs(bus, addr, BMP280_REG_CHIP_ID, chip_id, 1U) != 0) {
        return -1;
    }
    if (*chip_id != 0x58U && *chip_id != 0x60U) {
        return -1;
    }
    return 0;
}

static uint16_t u16_le(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static int16_t s16_le(const uint8_t *p) {
    return (int16_t)u16_le(p);
}

/* Linear barometric altitude approx (accurate within <1% for 0..300m AGL,
 * avoids needing powf() on bare-metal RV32IM):
 *   h ≈ 44330 * (1 - (P/P0)^0.190263) ≈ 8434.5 * (1 - P/P0)
 * With 2nd-order Taylor term for even better accuracy:
 *   let x = 1 - P/P0; h ≈ 8434.5 * x + 3417.0 * x^2
 */
static float pressure_to_rel_alt(float p_pa, float p0_pa) {
    if (p0_pa <= 1000.0f) return 0.0f;
    float x = 1.0f - (p_pa / p0_pa);
    return 8434.5f * x + 3417.0f * x * x;
}

static int read_pt_raw(bmp280_t *baro, float *out_temp_c, float *out_press_pa) {
    uint8_t raw[6];
    if (i2c_read_regs(baro->bus, baro->addr, BMP280_REG_PRESS_MSB, raw, 6U) != 0) {
        return -1;
    }

    int32_t adc_P = (int32_t)(((uint32_t)raw[0] << 12) | ((uint32_t)raw[1] << 4) | ((uint32_t)raw[2] >> 4));
    int32_t adc_T = (int32_t)(((uint32_t)raw[3] << 12) | ((uint32_t)raw[4] << 4) | ((uint32_t)raw[5] >> 4));

    /* Bosch datasheet 32-bit integer compensation */
    int32_t var1 = ((((adc_T >> 3) - ((int32_t)baro->dig_T1 << 1))) * ((int32_t)baro->dig_T2)) >> 11;
    int32_t var2 = (((((adc_T >> 4) - ((int32_t)baro->dig_T1)) *
                      ((adc_T >> 4) - ((int32_t)baro->dig_T1))) >> 12) *
                    ((int32_t)baro->dig_T3)) >> 14;
    baro->t_fine = var1 + var2;
    int32_t T = (baro->t_fine * 5 + 128) >> 8; /* 0.01 deg C */
    *out_temp_c = (float)T * 0.01f;

    int32_t p1 = ((baro->t_fine) >> 1) - 64000;
    int32_t p2 = (((p1 >> 2) * (p1 >> 2)) >> 11) * ((int32_t)baro->dig_P6);
    p2 = p2 + ((p1 * ((int32_t)baro->dig_P5)) << 1);
    p2 = (p2 >> 2) + (((int32_t)baro->dig_P4) << 16);
    p1 = (((baro->dig_P3 * (((p1 >> 2) * (p1 >> 2)) >> 13)) >> 3) +
          ((((int32_t)baro->dig_P2) * p1) >> 1)) >> 18;
    p1 = (((32768 + p1)) * ((int32_t)baro->dig_P1)) >> 15;
    if (p1 == 0) {
        return -2;
    }

    uint32_t p = (((uint32_t)(((int32_t)1048576) - adc_P) - (uint32_t)(p2 >> 12))) * 3125U;
    if (p < 0x80000000UL) {
        p = (p << 1) / (uint32_t)p1;
    } else {
        p = (p / (uint32_t)p1) * 2U;
    }
    p1 = (((int32_t)baro->dig_P9) * ((int32_t)(((p >> 3) * (p >> 3)) >> 13))) >> 12;
    p2 = (((int32_t)(p >> 2)) * ((int32_t)baro->dig_P8)) >> 13;
    p = (uint32_t)((int32_t)p + ((p1 + p2 + baro->dig_P7) >> 4));
    *out_press_pa = (float)p;
    return 0;
}

int bmp280_init(bmp280_t *baro) {
    baro->healthy = 0U;
    baro->chip_id = 0U;
    baro->ground_pressure_pa = 101325.0f;
    baro->pressure_pa = 101325.0f;
    baro->temp_c = 25.0f;
    baro->rel_alt_m = 0.0f;
    baro->rel_alt_filt_m = 0.0f;
    baro->climb_mps = 0.0f;

    static const uint8_t buses[2] = { 1U, 0U };
    static const uint8_t addrs[2] = { 0x76U, 0x77U };

    uint8_t found = 0U;
    for (int bi = 0; bi < 2 && !found; bi++) {
        i2c_init(buses[bi], I2C_CLOCK_HZ);
        time_delay_ms(2U);
        for (int ai = 0; ai < 2 && !found; ai++) {
            uint8_t id = 0U;
            if (probe_bmp(buses[bi], addrs[ai], &id) == 0) {
                baro->bus = buses[bi];
                baro->addr = addrs[ai];
                baro->chip_id = id;
                found = 1U;
            }
        }
    }
    if (!found) {
        return -1;
    }

    /* Read 24 bytes of factory calibration in two 12-byte chunks (16B FIFO limit!) */
    uint8_t c[24];
    if (i2c_read_regs(baro->bus, baro->addr, BMP280_REG_CALIB00, c, 12U) != 0) return -2;
    if (i2c_read_regs(baro->bus, baro->addr, (uint8_t)(BMP280_REG_CALIB00 + 12U), c + 12, 12U) != 0) return -3;

    baro->dig_T1 = u16_le(&c[0]);
    baro->dig_T2 = s16_le(&c[2]);
    baro->dig_T3 = s16_le(&c[4]);
    baro->dig_P1 = u16_le(&c[6]);
    baro->dig_P2 = s16_le(&c[8]);
    baro->dig_P3 = s16_le(&c[10]);
    baro->dig_P4 = s16_le(&c[12]);
    baro->dig_P5 = s16_le(&c[14]);
    baro->dig_P6 = s16_le(&c[16]);
    baro->dig_P7 = s16_le(&c[18]);
    baro->dig_P8 = s16_le(&c[20]);
    baro->dig_P9 = s16_le(&c[22]);

    /* Config: standby 0.5 ms, IIR filter x4 (0x08) */
    if (i2c_write_reg(baro->bus, baro->addr, BMP280_REG_CONFIG, 0x08U) != 0) return -4;
    /* Ctrl meas: temp x2, press x16, normal mode (0x57) */
    if (i2c_write_reg(baro->bus, baro->addr, BMP280_REG_CTRL_MEAS, 0x57U) != 0) return -5;

    time_delay_ms(50U);
    baro->healthy = 1U;
    return 0;
}

int bmp280_calibrate_ground(bmp280_t *baro, uint8_t samples) {
    if (!baro->healthy || samples == 0U) return -1;
    float sum = 0.0f;
    uint8_t good = 0U;
    for (uint8_t i = 0; i < samples; i++) {
        float t, p;
        if (read_pt_raw(baro, &t, &p) == 0 && p > 30000.0f && p < 120000.0f) {
            sum += p;
            good++;
        }
        time_delay_ms(20U);
    }
    if (good < (samples / 2U)) return -2;
    baro->ground_pressure_pa = sum / (float)good;
    baro->pressure_pa = baro->ground_pressure_pa;
    baro->rel_alt_m = 0.0f;
    baro->rel_alt_filt_m = 0.0f;
    baro->climb_mps = 0.0f;
    return 0;
}

int bmp280_read(bmp280_t *baro, float dt_s) {
    if (!baro->healthy) return -1;
    float t, p;
    if (read_pt_raw(baro, &t, &p) != 0) return -1;
    if (p < 30000.0f || p > 120000.0f) return -2;

    baro->temp_c = t;
    baro->pressure_pa = p;
    /* Save current altitude to estimate vertical speed (climb rate) below */
    float prev_alt = baro->rel_alt_filt_m;
    baro->rel_alt_m = pressure_to_rel_alt(p, baro->ground_pressure_pa);
    /* Exponential low-pass filter (85% previous + 15% new) suppresses pressure noise */
    baro->rel_alt_filt_m = 0.85f * baro->rel_alt_filt_m + 0.15f * baro->rel_alt_m;

    if (dt_s > 0.001f) {
        float v_raw = (baro->rel_alt_filt_m - prev_alt) / dt_s;
        baro->climb_mps = 0.85f * baro->climb_mps + 0.15f * v_raw;
    }
    return 0;
}

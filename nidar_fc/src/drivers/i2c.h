/* ============================================================================
 * i2c.h - Interface for THEJAS32 I2C master driver (I2C0 / I2C1 / ADC bus).
 * Used by MPU-6050 IMU and BMP280/BME280 barometer sensors.
 * ============================================================================ */

#ifndef FC_I2C_H
#define FC_I2C_H

#include <stdint.h>

void i2c_init(uint8_t id, uint32_t clock_hz);
int  i2c_probe(uint8_t id, uint8_t addr7);
int  i2c_write_reg(uint8_t id, uint8_t addr7, uint8_t reg, uint8_t val);
int  i2c_read_regs(uint8_t id, uint8_t addr7, uint8_t reg, uint8_t *buf, uint8_t len);

#endif /* FC_I2C_H */

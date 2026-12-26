/* ============================================================================
 * mpu6050.c - I2C driver for MPU-6050 6-axis IMU (GY-521 / compatible clones).
 * Auto-probes I2C1 then I2C0 at 0x68/0x69, configures 42 Hz DLPF and 250 Hz
 * sample rate, calibrates resting gyro drift at boot, and burst-reads all axes.
 * ============================================================================ */

#include "mpu6050.h"
#include "../config.h"
#include "../drivers/i2c.h"
#include "../drivers/time.h"

#define REG_SMPLRT_DIV   0x19U
#define REG_CONFIG       0x1AU
#define REG_GYRO_CONFIG  0x1BU
#define REG_ACCEL_CONFIG 0x1CU
#define REG_ACCEL_XOUT_H 0x3BU
#define REG_PWR_MGMT_1   0x6BU
#define REG_WHO_AM_I     0x75U

/* +/- 500 dps -> 65.5 LSB/(deg/s); +/- 4g -> 8192 LSB/g */
#define GYRO_SCALE_LSB   65.5f
#define ACCEL_SCALE_LSB  8192.0f

static int probe_bus_addr(uint8_t bus, uint8_t addr, uint8_t *who) {
    if (i2c_read_regs(bus, addr, REG_WHO_AM_I, who, 1) != 0) {
        return -1;
    }
    if (*who == 0x00U || *who == 0xFFU) {
        return -1;
    }
    return 0;
}

int mpu6050_init(mpu6050_t *imu) {
    imu->healthy = 0U;
    imu->who_am_i = 0U;
    imu->gyro_bias[0] = imu->gyro_bias[1] = imu->gyro_bias[2] = 0.0f;
    imu->gx_dps = imu->gy_dps = imu->gz_dps = 0.0f;
    imu->ax_g = imu->ay_g = 0.0f;
    imu->az_g = 1.0f;

    /* Try I2C1 first (ARIES v3 default header SDA1/SCL1), then I2C0 */
    static const uint8_t buses[2] = { 1U, 0U };
    static const uint8_t addrs[2] = { 0x68U, 0x69U };

    uint8_t found = 0U;
    for (int bi = 0; bi < 2 && !found; bi++) {
        i2c_init(buses[bi], I2C_CLOCK_HZ);
        time_delay_ms(5U);
        for (int ai = 0; ai < 2 && !found; ai++) {
            uint8_t who = 0U;
            if (probe_bus_addr(buses[bi], addrs[ai], &who) == 0) {
                imu->bus = buses[bi];
                imu->addr = addrs[ai];
                imu->who_am_i = who;
                found = 1U;
            }
        }
    }

    if (!found) {
        return -1;
    }

    /* Wake up, select PLL with X-axis gyro reference */
    if (i2c_write_reg(imu->bus, imu->addr, REG_PWR_MGMT_1, 0x01U) != 0) return -2;
    time_delay_ms(50U);

    /* DLPF ~42 Hz (internal 1 kHz Fs) */
    if (i2c_write_reg(imu->bus, imu->addr, REG_CONFIG, 0x03U) != 0) return -3;
    /* Sample rate = 1000 / (1 + 3) = 250 Hz */
    if (i2c_write_reg(imu->bus, imu->addr, REG_SMPLRT_DIV, 0x03U) != 0) return -4;
    /* Gyro +/- 500 dps */
    if (i2c_write_reg(imu->bus, imu->addr, REG_GYRO_CONFIG, 0x08U) != 0) return -5;
    /* Accel +/- 4g */
    if (i2c_write_reg(imu->bus, imu->addr, REG_ACCEL_CONFIG, 0x08U) != 0) return -6;

    time_delay_ms(10U);
    imu->healthy = 1U;
    return 0;
}

static int read_raw(mpu6050_t *imu, int16_t accel[3], int16_t gyro[3]) {
    /* Read accel(6) + temp(2) + gyro(6) in one 14-byte burst (fits 16B I2C FIFO) */
    uint8_t buf[14];
    if (i2c_read_regs(imu->bus, imu->addr, REG_ACCEL_XOUT_H, buf, 14U) != 0) {
        return -1;
    }
    accel[0] = (int16_t)(((uint16_t)buf[0]  << 8) | buf[1]);  /* Big-endian signed 16-bit */
    accel[1] = (int16_t)(((uint16_t)buf[2]  << 8) | buf[3]);
    accel[2] = (int16_t)(((uint16_t)buf[4]  << 8) | buf[5]);
    /* buf[6..7] = temperature (unused) */
    gyro[0]  = (int16_t)(((uint16_t)buf[8]  << 8) | buf[9]);
    gyro[1]  = (int16_t)(((uint16_t)buf[10] << 8) | buf[11]);
    gyro[2]  = (int16_t)(((uint16_t)buf[12] << 8) | buf[13]);
    return 0;
}

int mpu6050_calibrate_gyro(mpu6050_t *imu, uint16_t samples) {
    if (!imu->healthy || samples == 0U) return -1;

    int32_t sum_g[3] = { 0, 0, 0 };
    uint16_t good = 0U;

    for (uint16_t i = 0; i < samples; i++) {
        int16_t a[3], g[3];
        if (read_raw(imu, a, g) == 0) {
            sum_g[0] += g[0];
            sum_g[1] += g[1];
            sum_g[2] += g[2];
            good++;
        }
        time_delay_ms(2U);
    }

    if (good < (samples / 2U)) {
        return -2;
    }

    imu->gyro_bias[0] = (float)sum_g[0] / (float)good;
    imu->gyro_bias[1] = (float)sum_g[1] / (float)good;
    imu->gyro_bias[2] = (float)sum_g[2] / (float)good;
    return 0;
}

int mpu6050_read(mpu6050_t *imu) {
    if (!imu->healthy) return -1;

    int16_t a[3], g[3];
    if (read_raw(imu, a, g) != 0) {
        return -1;
    }

    /* Apply board-orientation sign flips (config.h) and convert raw LSB to g */
    imu->ax_g = (float)(a[0] * IMU_SIGN_AX) / ACCEL_SCALE_LSB;
    imu->ay_g = (float)(a[1] * IMU_SIGN_AY) / ACCEL_SCALE_LSB;
    imu->az_g = (float)(a[2] * IMU_SIGN_AZ) / ACCEL_SCALE_LSB;

    /* Subtract resting gyro bias, apply sign flips, and convert raw LSB to deg/s */
    imu->gx_dps = (((float)g[0] - imu->gyro_bias[0]) * (float)IMU_SIGN_GX) / GYRO_SCALE_LSB;
    imu->gy_dps = (((float)g[1] - imu->gyro_bias[1]) * (float)IMU_SIGN_GY) / GYRO_SCALE_LSB;
    imu->gz_dps = (((float)g[2] - imu->gyro_bias[2]) * (float)IMU_SIGN_GZ) / GYRO_SCALE_LSB;
    return 0;
}

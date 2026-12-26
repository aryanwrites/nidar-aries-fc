/* ============================================================================
 * mpu6050.h - Data types and interface for MPU-6050 6-axis IMU (accel + gyro).
 * Provides calibrated angular rates (deg/s) and linear acceleration (g).
 * ============================================================================ */

#ifndef FC_MPU6050_H
#define FC_MPU6050_H

#include <stdint.h>

typedef struct {
    uint8_t bus;
    uint8_t addr;
    uint8_t who_am_i;
    uint8_t healthy;

    /* Calibrated gyro bias (raw LSB) */
    float gyro_bias[3];

    /* Latest calibrated measurements */
    float gx_dps, gy_dps, gz_dps;
    float ax_g, ay_g, az_g;
} mpu6050_t;

/* Auto-probes I2C1 and I2C0 at 0x68 and 0x69. Returns 0 on success. */
int mpu6050_init(mpu6050_t *imu);

/* Collects N stationary samples to compute gyro bias offsets. */
int mpu6050_calibrate_gyro(mpu6050_t *imu, uint16_t samples);

/* Reads 14-byte burst (accel + temp + gyro) and updates scaled values. */
int mpu6050_read(mpu6050_t *imu);

#endif /* FC_MPU6050_H */

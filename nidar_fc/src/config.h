#ifndef FC_CONFIG_H
#define FC_CONFIG_H

/* ============================================================================
 * config.h - Central tuning and wiring configuration for NIDAR Quad-X FC.
 * Edit this file to change baud rates, ESC limits, throttle safety cap,
 * PID gains, flight mode thresholds, or IMU axis directions.
 *
 * Hardware:
 *   Frame:   Quad-X
 *   PDB:     RD PDB 150A Advanced (5V/3A BEC1 -> ARIES v3 5V + GND)
 *   Battery: Bonka 14.8V 4200mAh 35C 4S LiPo
 *   Motors:  RD3110 900KV (4x)
 *   ESCs:    RD S-Series ESC 25A (4x, PWM 1100-1900 us @ 50 Hz, no BEC)
 *   RC RX:   REC BT-101 867.5 MHz LoRa (SBUS 100000 8E2) on UART1 RX
 *            (or FlySky iBUS 115200 8N1 via RC_PROTOCOL below)
 *   IMU:     MPU-6050 (auto-probed on I2C1 and I2C0 at 0x68 / 0x69)
 * ============================================================================ */

/* Control loop rate (Hz) */
#define LOOP_HZ              250U
#define LOOP_PERIOD_US       (1000000U / LOOP_HZ)

/* Telemetry rate over UART0 (USB-serial @ 115200) */
#define TELEMETRY_HZ         4U
#define TELEMETRY_PERIOD_US  (1000000U / TELEMETRY_HZ)

/* ESC PWM settings (RD S-Series ESC 25A datasheet: 50 Hz, 1100-1900 us) */
#define ESC_PWM_FREQ_HZ      50U
#define ESC_PERIOD_US        20000U   /* 20 ms = 50 Hz */
#define ESC_MIN_US           1100U    /* Disarmed / motor stop */
#define ESC_IDLE_US          1160U    /* Gentle spin when armed */
#define ESC_MAX_US           1900U    /* Full ESC signal range */

/* IMPORTANT SAFETY CAP for 25A ESCs driving RD3110 900KV motors on 4S.
 * Start conservatively at 1450 us during initial bench/hover testing,
 * measure current draw, and only raise once temperatures/currents are safe! */
#define ESC_SOFT_CAP_US      1450U

/* PWM channel assignment for Quad-X (viewed from above, nose UP):
 *   M4 (CW,  PWM3)  \   /  M1 (CCW, PWM0)
 *                    [X]
 *   M3 (CCW, PWM2)  /   \  M2 (CW,  PWM1)
 */
#define MOTOR_CH_M1_FR       0U
#define MOTOR_CH_M2_RR       1U
#define MOTOR_CH_M3_RL       2U
#define MOTOR_CH_M4_FL       3U

/* Peripheral selection (ARIES v3 has 3 hardware UARTs):
 *   UART0: MAVLink -> Tarang Tele 86520 (865-867 MHz @ 57600) or USB-C
 *          (unplug Tarang TX/RX while flashing over USB!)
 *   UART1: RC RX -> REC BT-101 (SBUS 100000 8E2, inverted logic -> use inverter)
 *          or FlySky iBUS (115200 8N1) when RC_PROTOCOL == RC_PROTOCOL_IBUS
 *   UART2: BotNavigator GNSS V1 (u-blox M10, NMEA @ 115200;
 *          onboard LIS3MDLTR compass connects to I2C SDA/SCL)
 */
#define RC_PROTOCOL_IBUS     1U
#define RC_PROTOCOL_SBUS     2U
#define RC_PROTOCOL          RC_PROTOCOL_SBUS  /* REC BT-101 (SBUS 100000 8E2) */

#define MAVLINK_UART_ID      0U
#define MAVLINK_BAUD         57600UL  /* Tarang Tele 86520 default (set 115200UL for direct USB) */
#define RC_UART_ID           1U
#if RC_PROTOCOL == RC_PROTOCOL_SBUS
#define RC_BAUD              100000UL /* SBUS standard baud (8E2) */
#else
#define RC_BAUD              115200UL /* FlySky iBUS standard baud (8N1) */
#endif
#define IBUS_UART_ID         RC_UART_ID
#define GPS_UART_ID          2U
#define GPS_BAUD             115200UL /* BotNavigator GNSS V1 (u-blox M10) default */
#define I2C_CLOCK_HZ         100000UL /* 100 kHz reliable start (can bump to 400000) */

/* Altitude Hold (BMP280 / BME280 barometer on I2C1/I2C0) */
#define BARO_HZ              20U
#define BARO_PERIOD_US       (1000000U / BARO_HZ)
#define ESC_HOVER_EST_US     1300U
#define ALTHOLD_KP           35.0f
#define ALTHOLD_KI           8.0f
#define ALTHOLD_KD           25.0f

/* RC failsafe and arming thresholds */
#define RC_TIMEOUT_US        500000U  /* 0.5 s without valid frame -> failsafe disarm */
#define IBUS_TIMEOUT_US      RC_TIMEOUT_US
#define RC_ARM_SWITCH_CH     4U       /* CH5 (0-indexed: 4) */
#define RC_MODE_SWITCH_CH    5U       /* CH6 (0-indexed: 5) */
#define RC_ARM_ON_THRESHOLD  1700U
#define RC_ARM_OFF_THRESHOLD 1300U
#define RC_THROTTLE_LOW_MAX  1150U    /* Must be below this to arm */
#define RC_DEADBAND_US       10       /* Center stick deadband */

/* Desired max rates / angles */
#define MAX_ANGLE_DEG        30.0f    /* Angle (stabilize) mode max tilt */
#define MAX_RATE_RP_DPS      180.0f   /* Roll/pitch max rate (deg/s) */
#define MAX_RATE_YAW_DPS     150.0f   /* Yaw max rate (deg/s) */

/* Starting conservative PID gains (MUST be tuned with tether/care!) */
#define ANGLE_KP_ROLL        3.0f     /* deg -> target deg/s */
#define ANGLE_KP_PITCH       3.0f

#define RATE_KP_ROLL         0.9f
#define RATE_KI_ROLL         0.4f
#define RATE_KD_ROLL         0.015f

#define RATE_KP_PITCH        0.9f
#define RATE_KI_PITCH        0.4f
#define RATE_KD_PITCH        0.015f

#define RATE_KP_YAW          2.0f
#define RATE_KI_YAW          0.3f
#define RATE_KD_YAW          0.0f

#define PID_I_LIMIT          120.0f   /* Integral windup clamp (us) */
#define PID_OUT_LIMIT        250.0f   /* Per-axis authority clamp (us) */

/* Complementary filter blend (0.98 gyro / 0.02 accel) */
#define CF_ALPHA             0.98f

/* Axis sign inversion (adjust after checking telemetry vs physical tilt!) */
#define IMU_SIGN_GX          1
#define IMU_SIGN_GY          1
#define IMU_SIGN_GZ          1
#define IMU_SIGN_AX          1
#define IMU_SIGN_AY          1
#define IMU_SIGN_AZ          1

#endif /* FC_CONFIG_H */

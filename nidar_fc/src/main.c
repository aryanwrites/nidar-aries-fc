/* ============================================================================
 * main.c - Top-level flight controller loop and task scheduler.
 * Runs hardware boot checks, polls iBUS/GPS/MAVLink continuously, reads the
 * barometer at 20 Hz, runs the stabilization/AltHold/Nav/PID/mixer loop at
 * 250 Hz, updates the RGB status LED, and streams MAVLink to Mission Planner.
 * ============================================================================ */

#include <stdint.h>

#include "config.h"
#include "drivers/time.h"
#include "drivers/gpio.h"
#include "drivers/uart.h"
#include "drivers/pwm.h"
#include "sensors/mpu6050.h"
#include "sensors/bmp280.h"
#include "sensors/gps.h"
#if RC_PROTOCOL == RC_PROTOCOL_SBUS
#include "sensors/sbus.h"
#define rc_rx_init         sbus_init
#define rc_rx_poll         sbus_poll
#define rc_rx_is_connected sbus_is_connected
#else
#include "sensors/ibus.h"
#define rc_rx_init         ibus_init
#define rc_rx_poll         ibus_poll
#define rc_rx_is_connected ibus_is_connected
#endif
#include "fc/attitude.h"
#include "fc/pid.h"
#include "fc/althold.h"
#include "fc/nav.h"
#include "fc/mixer.h"
#include "mavlink/mavlink.h"

/* Zeros out small stick jitter near center so the drone doesn't slowly drift */
static float apply_deadband(float norm, float deadband_norm) {
    if (norm > -deadband_norm && norm < deadband_norm) return 0.0f;
    return norm;
}

/* Converts RC pulse (1000..2000 us) into normalized stick value (-1.0..+1.0) */
static float ch_to_norm(uint16_t ch_us) {
    float norm = ((float)ch_us - 1500.0f) / 500.0f;
    if (norm < -1.0f) norm = -1.0f;
    if (norm >  1.0f) norm =  1.0f;
    return apply_deadband(norm, (float)RC_DEADBAND_US / 500.0f);
}

/* Scales RC throttle (1000..2000 us) into [ESC_MIN_US .. ESC_SOFT_CAP_US] */
static uint16_t map_throttle_us(uint16_t rc_thr_us) {
    if (rc_thr_us <= 1000U) return ESC_MIN_US;
    if (rc_thr_us >= 2000U) return ESC_SOFT_CAP_US;
    uint32_t span = (uint32_t)(ESC_SOFT_CAP_US - ESC_MIN_US);
    return (uint16_t)(ESC_MIN_US + (((uint32_t)(rc_thr_us - 1000U) * span) / 1000U));
}

/* Validates required sensors before allowing mode switches (blocks unsafe modes) */
static uint8_t try_set_mode(mavlink_t *mav, althold_t *ah, nav_t *nav,
                            uint32_t *cur_mode, uint32_t req_mode,
                            uint8_t baro_ok, uint8_t gps_ok,
                            float cur_alt_m, uint16_t cur_thr_us,
                            const gps_t *gps) {
    if (req_mode == MODE_ALT_HOLD && !baro_ok) {
        mavlink_send_statustext(mav, 4U, "ALT_HOLD needs BMP280 baro");
        return 0U;
    }
    if ((req_mode == MODE_AUTO || req_mode == MODE_RTL || req_mode == MODE_LOITER) &&
        (!baro_ok || !gps_ok)) {
        mavlink_send_statustext(mav, 4U, "NAV modes need GPS + baro");
        return 0U;
    }
    if (req_mode == MODE_AUTO && nav->count == 0U) {
        mavlink_send_statustext(mav, 4U, "AUTO: No mission uploaded");
        return 0U;
    }

    if (req_mode == MODE_ALT_HOLD || req_mode == MODE_AUTO ||
        req_mode == MODE_RTL || req_mode == MODE_LOITER) {
        althold_engage(ah, cur_alt_m, (float)cur_thr_us);
    } else {
        althold_disengage(ah);
    }

    if (req_mode == MODE_AUTO) {
        nav->current_idx = 0U;
        nav->mission_complete = 0U;
    } else if (req_mode == MODE_LOITER && gps_ok) {
        /* Hold current position as temporary loiter target */
        nav->cmd_alt_m = cur_alt_m;
    }
    (void)gps;

    *cur_mode = req_mode;
    return 1U;
}

int main(void) {
    /* 1. Immediately drive all ESC outputs to SAFE IDLE (1100 us) */
    pwm_esc_init();
    gpio_led_init();
    gpio_led_set_rgb(1, 0, 0); /* Red during boot */

    /* 2. Init UART0 (MAVLink/Mission Planner), UART1 (RC RX), UART2 (GPS) */
    uart_init(MAVLINK_UART_ID, MAVLINK_BAUD);
#if RC_PROTOCOL == RC_PROTOCOL_SBUS
    uart_init_8e2(RC_UART_ID,  RC_BAUD);   /* REC BT-101 SBUS: 100000 8E2 */
#else
    uart_init(RC_UART_ID,      RC_BAUD);   /* FlySky iBUS: 115200 8N1 */
#endif
    uart_init(GPS_UART_ID,     GPS_BAUD);

    /* 3. Init & calibrate IMU (auto-probes I2C1 and I2C0 at 0x68/0x69) */
    mpu6050_t imu;
    uint8_t imu_init_ok = (mpu6050_init(&imu) == 0) ? 1U : 0U;
    if (imu_init_ok) {
        mpu6050_calibrate_gyro(&imu, 500U);
    }

    /* 4. Auto-probe BMP280/BME280 barometer (0x76/0x77 on I2C1/I2C0) */
    bmp280_t baro;
    uint8_t baro_ok = (bmp280_init(&baro) == 0) ? 1U : 0U;
    if (baro_ok) {
        bmp280_calibrate_ground(&baro, 25U);
    }

    /* 5. Init GPS, RC RX, attitude filter, PIDs, AltHold, Navigation */
    gps_t gps;
    gps_init(&gps, GPS_UART_ID);

    rc_rx_t rx;
    rc_rx_init(&rx, RC_UART_ID);

    attitude_t att;
    attitude_init(&att);

    pid_t pid_roll, pid_pitch, pid_yaw;
    pid_init(&pid_roll,  RATE_KP_ROLL,  RATE_KI_ROLL,  RATE_KD_ROLL,  PID_I_LIMIT, PID_OUT_LIMIT);
    pid_init(&pid_pitch, RATE_KP_PITCH, RATE_KI_PITCH, RATE_KD_PITCH, PID_I_LIMIT, PID_OUT_LIMIT);
    pid_init(&pid_yaw,   RATE_KP_YAW,   RATE_KI_YAW,   RATE_KD_YAW,   PID_I_LIMIT, PID_OUT_LIMIT);

    althold_t ah;
    althold_init(&ah, (float)ESC_HOVER_EST_US, ALTHOLD_KP, ALTHOLD_KI, ALTHOLD_KD);

    nav_t nav;
    nav_init(&nav);

    /* Tunable parameters exposed directly in Mission Planner -> Config/Full Parameter List */
    float p_ang_kp = ANGLE_KP_ROLL;
    mav_param_t params[] = {
        { "ANG_KP",    &p_ang_kp },
        { "RP_KP",     &pid_roll.kp },
        { "RP_KI",     &pid_roll.ki },
        { "RP_KD",     &pid_roll.kd },
        { "YAW_KP",    &pid_yaw.kp },
        { "YAW_KI",    &pid_yaw.ki },
        { "ALT_KP",    &ah.kp },
        { "ALT_KI",    &ah.ki },
        { "ALT_KD",    &ah.kd },
        { "WP_RADIUS", &nav.wp_radius_m },
        { "NAV_TILT",  &nav.max_tilt_deg },
    };

    mavlink_t mav;
    mavlink_init(&mav, MAVLINK_UART_ID, params, (uint16_t)(sizeof(params) / sizeof(params[0])));

    mavlink_send_statustext(&mav, 6U, "NIDAR ARIES v3 FC Ready");
    mavlink_send_statustext(&mav, imu_init_ok ? 6U : 3U,
                            imu_init_ok ? "IMU MPU6050 OK" : "IMU NOT FOUND");
    mavlink_send_statustext(&mav, baro_ok ? 6U : 4U,
                            baro_ok ? "BARO BMP280 OK" : "BARO not connected");

    uint8_t  armed = 0U;
    uint32_t flight_mode = MODE_STABILIZE;
    motor_outputs_t mot = { { ESC_MIN_US, ESC_MIN_US, ESC_MIN_US, ESC_MIN_US } };
    int32_t loiter_lat_e7 = 0, loiter_lon_e7 = 0;

    uint32_t last_loop_us  = time_micros();
    uint32_t last_baro_us  = last_loop_us;
    uint32_t last_hb_us    = last_loop_us;
    uint32_t last_att_us   = last_loop_us;
    uint32_t last_rc_us    = last_loop_us;
    uint32_t last_gps_us   = last_loop_us;
    uint32_t blink_cnt     = 0U;
    uint8_t  last_sw_mode  = 0xFFU;

    while (1) {
        uint32_t now_us = time_micros();

        /* Continuously service all serial ports between 250 Hz ticks */
        rc_rx_poll(&rx, now_us);
        gps_poll(&gps, now_us);
        mavlink_poll(&mav, &nav, now_us);

        /* Handle barometer at 20 Hz */
        if (baro_ok && (uint32_t)(now_us - last_baro_us) >= BARO_PERIOD_US) {
            float bdt = (float)(uint32_t)(now_us - last_baro_us) * 1e-6f;
            last_baro_us = now_us;
            bmp280_read(&baro, bdt);
        }

        /* Handle Mission Planner commands */
        if (mav.req_cal_gyro) {
            mav.req_cal_gyro = 0U;
            if (!armed && imu.healthy) {
                mpu6050_calibrate_gyro(&imu, 300U);
                mavlink_send_statustext(&mav, 6U, "Gyro calibrated");
            }
        }
        if (mav.req_mode_valid) {
            mav.req_mode_valid = 0U;
            uint8_t gps_ok_now = gps_has_fix(&gps, now_us);
            uint16_t cur_thr = map_throttle_us(rx.ch[2]);
            if (try_set_mode(&mav, &ah, &nav, &flight_mode, mav.req_mode_value,
                             baro.healthy, gps_ok_now, baro.rel_alt_filt_m, cur_thr, &gps)) {
                if (flight_mode == MODE_LOITER && gps_ok_now) {
                    loiter_lat_e7 = gps.lat_e7;
                    loiter_lon_e7 = gps.lon_e7;
                }
            }
        }

        /* Fixed-rate 250 Hz control loop */
        if ((uint32_t)(now_us - last_loop_us) < LOOP_PERIOD_US) {
            continue;
        }
        float dt_s = (float)(uint32_t)(now_us - last_loop_us) * 1e-6f;
        last_loop_us = now_us;
        if (dt_s > 0.05f) dt_s = 1.0f / (float)LOOP_HZ;

        /* Keep pitch PID synced with Mission Planner RP_* params */
        pid_pitch.kp = pid_roll.kp;
        pid_pitch.ki = pid_roll.ki;
        pid_pitch.kd = pid_roll.kd;

        /* Read IMU & update attitude */
        uint8_t imu_ok = imu.healthy;
        if (imu_ok) {
            if (mpu6050_read(&imu) == 0) {
                attitude_update(&att,
                                imu.gx_dps, imu.gy_dps, imu.gz_dps,
                                imu.ax_g,   imu.ay_g,   imu.az_g,
                                dt_s);
            } else {
                imu_ok = 0U;
            }
        }

        uint8_t rc_ok  = rc_rx_is_connected(&rx, now_us);
        uint8_t gps_ok = gps_has_fix(&gps, now_us);
        uint16_t rc_thr = rx.ch[2];
        uint16_t rc_arm = rx.ch[RC_ARM_SWITCH_CH];

        /* Optional 3-pos mode switch on CH6 (only triggers when switch actually changes) */
        if (rc_ok) {
            uint8_t sw_pos = (rx.ch[RC_MODE_SWITCH_CH] < 1300U) ? 0U :
                             (rx.ch[RC_MODE_SWITCH_CH] < 1700U) ? 1U : 2U;
            if (sw_pos != last_sw_mode) {
                last_sw_mode = sw_pos;
                uint32_t desired = (sw_pos == 0U) ? MODE_STABILIZE :
                                   (sw_pos == 1U) ? MODE_ALT_HOLD : MODE_AUTO;
                if (try_set_mode(&mav, &ah, &nav, &flight_mode, desired,
                                 baro.healthy, gps_ok, baro.rel_alt_filt_m,
                                 map_throttle_us(rc_thr), &gps)) {
                    if (flight_mode == MODE_LOITER && gps_ok) {
                        loiter_lat_e7 = gps.lat_e7;
                        loiter_lon_e7 = gps.lon_e7;
                    }
                }
            }
        }

        /* Arming via MAVLink command OR FlySky CH5 switch */
        if (mav.req_arm_valid) {
            mav.req_arm_valid = 0U;
            if (mav.req_arm_value == 0U) {
                armed = 0U;
                mavlink_send_statustext(&mav, 6U, "Disarmed via GCS");
            } else if (imu_ok && rc_ok && rc_thr < RC_THROTTLE_LOW_MAX) {
                armed = 1U;
                pid_reset(&pid_roll);
                pid_reset(&pid_pitch);
                pid_reset(&pid_yaw);
                if (baro.healthy) bmp280_calibrate_ground(&baro, 10U);
                if (gps_ok) gps_set_home_here(&gps);
                mavlink_send_statustext(&mav, 6U, "Armed via GCS");
            } else {
                mavlink_send_statustext(&mav, 4U, "Arm refused: check IMU/RC/THR");
            }
        }

        /* Hard failsafe: drop motors immediately if IMU stops or RC signal times out */
        if (!imu_ok || !rc_ok) {
            if (armed) {
                mavlink_send_statustext(&mav, 2U, "FAILSAFE: Disarming!");
            }
            armed = 0U;
        } else if (rc_arm < RC_ARM_OFF_THRESHOLD) {
            armed = 0U;
        } else if (!armed && (rc_arm > RC_ARM_ON_THRESHOLD) && (rc_thr < RC_THROTTLE_LOW_MAX)) {
            armed = 1U;
            pid_reset(&pid_roll);
            pid_reset(&pid_roll);  /* Prevent leftover integral spike on takeoff */
            pid_reset(&pid_pitch);
            pid_reset(&pid_yaw);
            if (gps_ok && !gps.has_home) gps_set_home_here(&gps);
            mavlink_send_statustext(&mav, 6U, "Armed via RC");
        }

        /* Flight control computation */
        float roll_cmd = 0.0f, pitch_cmd = 0.0f, yaw_cmd = 0.0f;
        uint16_t thr_us = ESC_MIN_US;

        if (armed) {
            float rc_roll  = ch_to_norm(rx.ch[0]);
            float rc_pitch = ch_to_norm(rx.ch[1]);
            float rc_yaw   = ch_to_norm(rx.ch[3]);
            thr_us = map_throttle_us(rc_thr);

            float target_roll_deg  = rc_roll  * MAX_ANGLE_DEG;
            float target_pitch_deg = rc_pitch * MAX_ANGLE_DEG;

            /* Altitude Hold */
            if (ah.active && baro.healthy) {
                float climb_stick = apply_deadband(((float)rc_thr - 1500.0f) / 500.0f, 0.1f);
                thr_us = althold_update(&ah, baro.rel_alt_filt_m, baro.climb_mps, climb_stick, dt_s);
            }

            /* GPS Waypoint / RTL / Loiter outer position loop */
            float heading_deg = gps_ok ? gps.course_deg : att.yaw_deg;
            if ((flight_mode == MODE_AUTO) && gps_ok && nav.count > 0U && !nav.mission_complete) {
                const nav_wp_t *wp = &nav.wps[nav.current_idx];
                nav_update(&nav, gps.lat_e7, gps.lon_e7, heading_deg,
                           wp->lat_e7, wp->lon_e7, wp->alt_m, 1U);
                target_roll_deg  = nav.cmd_roll_deg;
                target_pitch_deg = nav.cmd_pitch_deg;
                if (ah.active) ah.target_alt_m = nav.cmd_alt_m;
                if (nav.reached_flag) {
                    nav.reached_flag = 0U;
                    mavlink_send_mission_reached(&mav, nav.reached_seq);
                    mavlink_send_mission_current(&mav, nav.current_idx);
                }
            } else if ((flight_mode == MODE_RTL) && gps_ok && gps.has_home) {
                nav_update(&nav, gps.lat_e7, gps.lon_e7, heading_deg,
                           gps.home_lat_e7, gps.home_lon_e7, 10.0f, 0U);
                target_roll_deg  = nav.cmd_roll_deg;
                target_pitch_deg = nav.cmd_pitch_deg;
                if (ah.active) ah.target_alt_m = 10.0f;
            } else if ((flight_mode == MODE_LOITER) && gps_ok) {
                nav_update(&nav, gps.lat_e7, gps.lon_e7, heading_deg,
                           loiter_lat_e7, loiter_lon_e7, ah.target_alt_m, 0U);
                target_roll_deg  = nav.cmd_roll_deg;
                target_pitch_deg = nav.cmd_pitch_deg;
            }

            float target_rate_r, target_rate_p;
            if (flight_mode == MODE_ACRO) {
                target_rate_r = rc_roll  * MAX_RATE_RP_DPS;
                target_rate_p = rc_pitch * MAX_RATE_RP_DPS;
            } else {
                target_rate_r = (target_roll_deg  - att.roll_deg)  * p_ang_kp;
                target_rate_p = (target_pitch_deg - att.pitch_deg) * p_ang_kp;
            }
            float target_rate_y = rc_yaw * MAX_RATE_YAW_DPS;

            if (rc_thr < RC_THROTTLE_LOW_MAX && !ah.active) {
                pid_reset(&pid_roll);
                pid_reset(&pid_pitch);
                pid_reset(&pid_yaw);
            } else {
                roll_cmd  = pid_update(&pid_roll,  target_rate_r, imu.gx_dps, dt_s);
                pitch_cmd = pid_update(&pid_pitch, target_rate_p, imu.gy_dps, dt_s);
                yaw_cmd   = pid_update(&pid_yaw,   target_rate_y, imu.gz_dps, dt_s);
            }
        }

        /* Convert armed/disarmed commands into 4 ESC PWM widths and write hardware */
        mixer_quad_x(armed, thr_us, roll_cmd, pitch_cmd, yaw_cmd, &mot);
        pwm_set_all_us(mot.m[0], mot.m[1], mot.m[2], mot.m[3]);

        /* RGB Status LED */
        /* RGB Status LED: Red blink=no IMU, Blue blink=no RC, Blue=disarmed, Green=ARMED */
        blink_cnt++;
        if (!imu_ok) {
            gpio_led_set_rgb((blink_cnt / 25U) & 1U, 0, 0);
        } else if (armed) {
            gpio_led_set_rgb(0, 1, 0);
        } else if (!rc_ok) {
            gpio_led_set_rgb(0, 0, (blink_cnt / 125U) & 1U);
        } else {
            gpio_led_set_rgb(0, 0, 1);
        }

        /* MAVLink telemetry scheduler (compatible with Mission Planner) */
        uint32_t boot_ms = now_us / 1000U;
        if ((uint32_t)(now_us - last_hb_us) >= 1000000U) {
            last_hb_us = now_us;
            mavlink_send_heartbeat(&mav, armed, flight_mode);
            mavlink_send_sys_status(&mav, imu_ok, baro.healthy, gps_ok, rc_ok);
        }
        if ((uint32_t)(now_us - last_att_us) >= 100000U) { /* 10 Hz HUD */
            last_att_us = now_us;
            mavlink_send_attitude(&mav, boot_ms, &att, &imu);
            float alt_m = baro.healthy ? baro.rel_alt_filt_m : 0.0f;
            int16_t hdg = (int16_t)(gps_ok ? gps.course_deg : att.yaw_deg);
            while (hdg < 0) hdg += 360;
            while (hdg >= 360) hdg -= 360;
            uint16_t thr_pct = (uint16_t)(((uint32_t)(thr_us - ESC_MIN_US) * 100U) /
                                          (ESC_MAX_US - ESC_MIN_US));
            mavlink_send_vfr_hud(&mav, gps.speed_mps, alt_m, baro.climb_mps, hdg, thr_pct);
        }
        if ((uint32_t)(now_us - last_rc_us) >= 200000U) { /* 5 Hz RC & ESCs */
            last_rc_us = now_us;
            mavlink_send_rc(&mav, boot_ms, &rx);
            mavlink_send_servo(&mav, boot_ms, &mot);
        }
        if ((uint32_t)(now_us - last_gps_us) >= 500000U) { /* 2 Hz GPS */
            last_gps_us = now_us;
            mavlink_send_gps(&mav, boot_ms, &gps, &baro,
                             gps_ok ? gps.course_deg : att.yaw_deg);
        }
    }
    return 0;
}

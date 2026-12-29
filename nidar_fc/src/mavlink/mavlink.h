/* ============================================================================
 * mavlink.h - Lightweight MAVLink v1 interface for Mission Planner over UART0.
 * Defines ArduCopter-compatible flight modes, live tuning parameters, RX
 * command flags, and telemetry transmit helpers (HUD, GPS, RC, ESC, Missions).
 * ============================================================================ */

#ifndef FC_MAVLINK_H
#define FC_MAVLINK_H

#include <stdint.h>
#include "../sensors/mpu6050.h"
#include "../sensors/bmp280.h"
#include "../sensors/gps.h"
#include "../config.h"
#if RC_PROTOCOL == RC_PROTOCOL_SBUS
#include "../sensors/sbus.h"
typedef sbus_t rc_rx_t;
#else
#include "../sensors/ibus.h"
typedef ibus_t rc_rx_t;
#endif
#include "../fc/attitude.h"
#include "../fc/mixer.h"
#include "../fc/nav.h"

/* ArduCopter-compatible custom_mode values for Mission Planner HUD/dropdown */
#define MODE_STABILIZE  0U
#define MODE_ACRO       1U
#define MODE_ALT_HOLD   2U
#define MODE_AUTO       3U
#define MODE_LOITER     5U
#define MODE_RTL        6U
#define MODE_LAND       9U

typedef struct {
    const char *name;
    float      *ptr;
} mav_param_t;

typedef struct {
    uint8_t  uart_id;
    uint8_t  sys_id;
    uint8_t  comp_id;
    uint8_t  seq;

    /* RX parser state (MAVLink v1: STX = 0xFE) */
    uint8_t  state;
    uint8_t  rx_len;
    uint8_t  rx_seq;
    uint8_t  rx_sys;
    uint8_t  rx_comp;
    uint8_t  rx_msgid;
    uint8_t  rx_payload[260];
    uint8_t  rx_idx;
    uint8_t  rx_crc_lo;

    /* Mission upload/download state */
    uint8_t  uploading_mission;
    uint16_t expected_wp_count;
    uint16_t next_wp_seq;
    uint32_t mission_last_us;

    /* Parameter list streaming */
    const mav_param_t *params;
    uint16_t param_count;
    uint8_t  sending_params;
    uint16_t param_send_idx;

    /* Inbound commands flagged for main loop */
    uint8_t  req_arm_valid;
    uint8_t  req_arm_value;
    uint8_t  req_mode_valid;
    uint32_t req_mode_value;
    uint8_t  req_cal_gyro;
} mavlink_t;

void mavlink_init(mavlink_t *m, uint8_t uart_id, const mav_param_t *params, uint16_t param_count);
void mavlink_poll(mavlink_t *m, nav_t *nav, uint32_t now_us);

void mavlink_send_heartbeat(mavlink_t *m, uint8_t armed, uint32_t mode);
void mavlink_send_sys_status(mavlink_t *m, uint8_t imu_ok, uint8_t baro_ok, uint8_t gps_ok, uint8_t rc_ok);
void mavlink_send_attitude(mavlink_t *m, uint32_t boot_ms, const attitude_t *att, const mpu6050_t *imu);
void mavlink_send_gps(mavlink_t *m, uint32_t boot_ms, const gps_t *gps, const bmp280_t *baro, float heading_deg);
void mavlink_send_vfr_hud(mavlink_t *m, float groundspeed, float alt_m, float climb_mps, int16_t hdg_deg, uint16_t thr_pct);
void mavlink_send_rc(mavlink_t *m, uint32_t boot_ms, const rc_rx_t *rx);
void mavlink_send_servo(mavlink_t *m, uint32_t boot_ms, const motor_outputs_t *mot);
void mavlink_send_statustext(mavlink_t *m, uint8_t severity, const char *text);
void mavlink_send_mission_current(mavlink_t *m, uint16_t seq);
void mavlink_send_mission_reached(mavlink_t *m, uint16_t seq);

#endif /* FC_MAVLINK_H */

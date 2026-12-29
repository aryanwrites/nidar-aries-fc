/* ============================================================================
 * mavlink.c - Lightweight MAVLink v1 encoder/decoder for Mission Planner.
 * Sends telemetry frames (HEARTBEAT, SYS_STATUS, ATTITUDE, VFR_HUD, GPS, RC,
 * SERVO, STATUSTEXT) and handles incoming arm/disarm, mode change, gyro cal,
 * live PID parameter read/write, and 32-waypoint mission upload/readback.
 * ============================================================================ */

#include "mavlink.h"
#include "../drivers/uart.h"

#define MAV_STX_V1                 0xFEU
#define MAV_TYPE_QUADROTOR         2U
#define MAV_AUTOPILOT_ARDUPILOT    3U
#define MAV_MODE_FLAG_CUSTOM_MODE  0x01U
#define MAV_MODE_FLAG_SAFETY_ARMED 0x80U
#define MAV_STATE_STANDBY          3U
#define MAV_STATE_ACTIVE           4U

/* Verified directly from mavlink/c_library_v1/common/common.h */
#define MSG_HEARTBEAT              0U
#define MSG_HEARTBEAT_LEN          9U
#define MSG_HEARTBEAT_CRC          50U

#define MSG_SYS_STATUS             1U
#define MSG_SYS_STATUS_LEN         31U
#define MSG_SYS_STATUS_CRC         124U

#define MSG_SET_MODE               11U
#define MSG_SET_MODE_CRC           89U

#define MSG_PARAM_REQUEST_READ     20U
#define MSG_PARAM_REQUEST_READ_CRC 214U

#define MSG_PARAM_REQUEST_LIST     21U
#define MSG_PARAM_REQUEST_LIST_CRC 159U

#define MSG_PARAM_VALUE            22U
#define MSG_PARAM_VALUE_LEN        25U
#define MSG_PARAM_VALUE_CRC        220U

#define MSG_PARAM_SET              23U
#define MSG_PARAM_SET_CRC          168U

#define MSG_GPS_RAW_INT            24U
#define MSG_GPS_RAW_INT_LEN        30U
#define MSG_GPS_RAW_INT_CRC        24U

#define MSG_ATTITUDE               30U
#define MSG_ATTITUDE_LEN           28U
#define MSG_ATTITUDE_CRC           39U

#define MSG_GLOBAL_POS_INT         33U
#define MSG_GLOBAL_POS_INT_LEN     28U
#define MSG_GLOBAL_POS_INT_CRC     104U

#define MSG_RC_CHANNELS_RAW        35U
#define MSG_RC_CHANNELS_RAW_LEN    22U
#define MSG_RC_CHANNELS_RAW_CRC    244U

#define MSG_SERVO_OUTPUT_RAW       36U
#define MSG_SERVO_OUTPUT_RAW_LEN   21U
#define MSG_SERVO_OUTPUT_RAW_CRC   222U

#define MSG_MISSION_ITEM           39U
#define MSG_MISSION_ITEM_LEN       37U
#define MSG_MISSION_ITEM_CRC       254U

#define MSG_MISSION_REQUEST        40U
#define MSG_MISSION_REQUEST_LEN    4U
#define MSG_MISSION_REQUEST_CRC    230U

#define MSG_MISSION_SET_CURRENT    41U
#define MSG_MISSION_SET_CUR_CRC    28U

#define MSG_MISSION_CURRENT        42U
#define MSG_MISSION_CURRENT_LEN    2U
#define MSG_MISSION_CURRENT_CRC    28U

#define MSG_MISSION_REQUEST_LIST   43U
#define MSG_MISSION_REQ_LIST_CRC   132U

#define MSG_MISSION_COUNT          44U
#define MSG_MISSION_COUNT_LEN      4U
#define MSG_MISSION_COUNT_CRC      221U

#define MSG_MISSION_CLEAR_ALL      45U
#define MSG_MISSION_CLEAR_CRC      232U

#define MSG_MISSION_ITEM_REACHED   46U
#define MSG_MISSION_REACHED_LEN    2U
#define MSG_MISSION_REACHED_CRC    11U

#define MSG_MISSION_ACK            47U
#define MSG_MISSION_ACK_LEN        3U
#define MSG_MISSION_ACK_CRC        153U

#define MSG_VFR_HUD                74U
#define MSG_VFR_HUD_LEN            20U
#define MSG_VFR_HUD_CRC            20U

#define MSG_COMMAND_LONG           76U
#define MSG_COMMAND_LONG_CRC       152U

#define MSG_COMMAND_ACK            77U
#define MSG_COMMAND_ACK_LEN        3U
#define MSG_COMMAND_ACK_CRC        143U

#define MSG_STATUSTEXT             253U
#define MSG_STATUSTEXT_LEN         51U
#define MSG_STATUSTEXT_CRC         83U

#define MAV_CMD_COMPONENT_ARM_DISARM 400U
#define MAV_CMD_DO_SET_MODE          176U
#define MAV_CMD_PREFLIGHT_CALIB      241U
#define MAV_RESULT_ACCEPTED          0U
#define MAV_RESULT_UNSUPPORTED       3U
#define MAV_MISSION_ACCEPTED         0U
#define MAV_MISSION_NO_SPACE         4U

#define DEG_TO_RAD 0.01745329f

/* MAVLink X.25 / MCRF4XX CRC-16 accumulator (verified against common.h) */
static uint16_t crc_accumulate(uint8_t data, uint16_t crc) {
    uint8_t tmp = (uint8_t)(data ^ (uint8_t)(crc & 0xFFU));
    tmp = (uint8_t)(tmp ^ (uint8_t)(tmp << 4));
    return (uint16_t)((crc >> 8) ^ ((uint16_t)tmp << 8) ^ ((uint16_t)tmp << 3) ^ ((uint16_t)tmp >> 4));
}

static uint16_t crc_extra_for_id(uint8_t id) {
    switch (id) {
        case MSG_SET_MODE:             return MSG_SET_MODE_CRC;
        case MSG_PARAM_REQUEST_READ:   return MSG_PARAM_REQUEST_READ_CRC;
        case MSG_PARAM_REQUEST_LIST:   return MSG_PARAM_REQUEST_LIST_CRC;
        case MSG_PARAM_SET:            return MSG_PARAM_SET_CRC;
        case MSG_MISSION_ITEM:         return MSG_MISSION_ITEM_CRC;
        case MSG_MISSION_REQUEST:      return MSG_MISSION_REQUEST_CRC;
        case MSG_MISSION_SET_CURRENT:  return MSG_MISSION_SET_CUR_CRC;
        case MSG_MISSION_REQUEST_LIST: return MSG_MISSION_REQ_LIST_CRC;
        case MSG_MISSION_COUNT:        return MSG_MISSION_COUNT_CRC;
        case MSG_MISSION_CLEAR_ALL:    return MSG_MISSION_CLEAR_CRC;
        case MSG_COMMAND_LONG:         return MSG_COMMAND_LONG_CRC;
        default:                       return 0xFFFFU;
    }
}

static void put_u16(uint8_t *b, uint16_t v) {
    b[0] = (uint8_t)(v & 0xFFU);
    b[1] = (uint8_t)((v >> 8) & 0xFFU);
}

static void put_i16(uint8_t *b, int16_t v) {
    put_u16(b, (uint16_t)v);
}

static void put_u32(uint8_t *b, uint32_t v) {
    b[0] = (uint8_t)(v & 0xFFU);
    b[1] = (uint8_t)((v >> 8) & 0xFFU);
    b[2] = (uint8_t)((v >> 16) & 0xFFU);
    b[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static void put_i32(uint8_t *b, int32_t v) {
    put_u32(b, (uint32_t)v);
}

static void put_f32(uint8_t *b, float v) {
    union { float f; uint32_t u; } u;
    u.f = v;
    put_u32(b, u.u);
}

static uint16_t get_u16(const uint8_t *b) {
    return (uint16_t)((uint16_t)b[0] | ((uint16_t)b[1] << 8));
}

static uint32_t get_u32(const uint8_t *b) {
    return (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
}

static float get_f32(const uint8_t *b) {
    union { float f; uint32_t u; } u;
    u.u = get_u32(b);
    return u.f;
}

static void zero_buf(uint8_t *b, uint8_t len) {
    for (uint8_t i = 0; i < len; i++) b[i] = 0U;
}

static int str_eq_n(const char *a, const char *b, uint8_t n) {
    for (uint8_t i = 0; i < n; i++) {
        if (a[i] != b[i]) return 0;
        if (a[i] == '\0') return 1;
    }
    return 1;
}

/* Builds and sends one MAVLink v1 packet: [0xFE, len, seq, sys, comp, id] + payload + CRC16 */
static void send_frame(mavlink_t *m, uint8_t msgid, const uint8_t *payload, uint8_t len, uint8_t crc_extra) {
    uint8_t hdr[6];
    hdr[0] = MAV_STX_V1;
    hdr[1] = len;
    hdr[2] = m->seq++;
    hdr[3] = m->sys_id;
    hdr[4] = m->comp_id;
    hdr[5] = msgid;

    uint16_t crc = 0xFFFFU;
    for (uint8_t i = 1; i < 6; i++) crc = crc_accumulate(hdr[i], crc);
    for (uint8_t i = 0; i < len; i++) crc = crc_accumulate(payload[i], crc);
    crc = crc_accumulate(crc_extra, crc);  /* Append XML schema hash byte */

    for (uint8_t i = 0; i < 6; i++) uart_putc(m->uart_id, (char)hdr[i]);
    for (uint8_t i = 0; i < len; i++) uart_putc(m->uart_id, (char)payload[i]);
    uart_putc(m->uart_id, (char)(crc & 0xFFU));
    uart_putc(m->uart_id, (char)((crc >> 8) & 0xFFU));
}

void mavlink_init(mavlink_t *m, uint8_t uart_id, const mav_param_t *params, uint16_t param_count) {
    m->uart_id = uart_id;
    m->sys_id = 1U;
    m->comp_id = 1U;
    m->seq = 0U;
    m->state = 0U;
    m->rx_len = 0U;
    m->rx_idx = 0U;
    m->uploading_mission = 0U;
    m->expected_wp_count = 0U;
    m->next_wp_seq = 0U;
    m->mission_last_us = 0U;
    m->params = params;
    m->param_count = param_count;
    m->sending_params = 0U;
    m->param_send_idx = 0U;
    m->req_arm_valid = 0U;
    m->req_arm_value = 0U;
    m->req_mode_valid = 0U;
    m->req_mode_value = 0U;
    m->req_cal_gyro = 0U;
}

static void send_param_value(mavlink_t *m, uint16_t idx) {
    if (!m->params || idx >= m->param_count) return;
    uint8_t p[MSG_PARAM_VALUE_LEN];
    zero_buf(p, sizeof(p));
    put_f32(&p[0], *m->params[idx].ptr);
    put_u16(&p[4], m->param_count);
    put_u16(&p[6], idx);
    const char *name = m->params[idx].name;
    for (uint8_t i = 0; i < 16U && name[i]; i++) {
        p[8 + i] = (uint8_t)name[i];
    }
    p[24] = 9U; /* MAV_PARAM_TYPE_REAL32 */
    send_frame(m, MSG_PARAM_VALUE, p, sizeof(p), MSG_PARAM_VALUE_CRC);
}

static void send_command_ack(mavlink_t *m, uint16_t cmd, uint8_t result) {
    uint8_t p[MSG_COMMAND_ACK_LEN];
    put_u16(&p[0], cmd);
    p[2] = result;
    send_frame(m, MSG_COMMAND_ACK, p, sizeof(p), MSG_COMMAND_ACK_CRC);
}

static void send_mission_request(mavlink_t *m, uint8_t gcs_sys, uint8_t gcs_comp, uint16_t seq) {
    uint8_t p[MSG_MISSION_REQUEST_LEN];
    put_u16(&p[0], seq);
    p[2] = gcs_sys;
    p[3] = gcs_comp;
    send_frame(m, MSG_MISSION_REQUEST, p, sizeof(p), MSG_MISSION_REQUEST_CRC);
}

static void send_mission_ack(mavlink_t *m, uint8_t gcs_sys, uint8_t gcs_comp, uint8_t type) {
    uint8_t p[MSG_MISSION_ACK_LEN];
    p[0] = gcs_sys;
    p[1] = gcs_comp;
    p[2] = type;
    send_frame(m, MSG_MISSION_ACK, p, sizeof(p), MSG_MISSION_ACK_CRC);
}

static void send_mission_item(mavlink_t *m, uint8_t gcs_sys, uint8_t gcs_comp, const nav_wp_t *wp) {
    uint8_t p[MSG_MISSION_ITEM_LEN];
    zero_buf(p, sizeof(p));
    put_f32(&p[16], (float)wp->lat_e7 * 1e-7f);
    put_f32(&p[20], (float)wp->lon_e7 * 1e-7f);
    put_f32(&p[24], wp->alt_m);
    put_u16(&p[28], wp->seq);
    put_u16(&p[30], wp->command);
    p[32] = gcs_sys;
    p[33] = gcs_comp;
    p[34] = wp->frame;
    p[35] = (wp->seq == 0U) ? 1U : 0U;
    p[36] = 1U;
    send_frame(m, MSG_MISSION_ITEM, p, sizeof(p), MSG_MISSION_ITEM_CRC);
}

/* Dispatches a CRC-validated incoming MAVLink packet from Mission Planner */
static void handle_msg(mavlink_t *m, nav_t *nav, uint32_t now_us) {
    const uint8_t *p = m->rx_payload;

    switch (m->rx_msgid) {
        case MSG_SET_MODE:
            m->req_mode_value = get_u32(&p[0]);
            m->req_mode_valid = 1U;
            break;

        case MSG_COMMAND_LONG: {
            float param1 = get_f32(&p[0]);
            float param2 = get_f32(&p[4]);
            float param3 = get_f32(&p[8]);
            uint16_t cmd = get_u16(&p[28]);
            if (cmd == MAV_CMD_COMPONENT_ARM_DISARM) {
                m->req_arm_value = (param1 > 0.5f) ? 1U : 0U;
                m->req_arm_valid = 1U;
                send_command_ack(m, cmd, MAV_RESULT_ACCEPTED);
            } else if (cmd == MAV_CMD_DO_SET_MODE) {
                m->req_mode_value = (uint32_t)param2;
                m->req_mode_valid = 1U;
                send_command_ack(m, cmd, MAV_RESULT_ACCEPTED);
            } else if (cmd == MAV_CMD_PREFLIGHT_CALIB && param1 > 0.5f) {
                m->req_cal_gyro = 1U;
                send_command_ack(m, cmd, MAV_RESULT_ACCEPTED);
            } else {
                (void)param3;
                send_command_ack(m, cmd, MAV_RESULT_UNSUPPORTED);
            }
            break;
        }

        case MSG_PARAM_REQUEST_LIST:
            m->sending_params = 1U;
            m->param_send_idx = 0U;
            break;

        case MSG_PARAM_REQUEST_READ: {
            int16_t idx = (int16_t)get_u16(&p[0]);
            if (idx >= 0 && (uint16_t)idx < m->param_count) {
                send_param_value(m, (uint16_t)idx);
            } else {
                const char *id = (const char *)&p[4];
                for (uint16_t i = 0; i < m->param_count; i++) {
                    if (str_eq_n(m->params[i].name, id, 16U)) {
                        send_param_value(m, i);
                        break;
                    }
                }
            }
            break;
        }

        case MSG_PARAM_SET: {
            float val = get_f32(&p[0]);
            const char *id = (const char *)&p[6];
            for (uint16_t i = 0; i < m->param_count; i++) {
                if (str_eq_n(m->params[i].name, id, 16U)) {
                    *m->params[i].ptr = val;
                    send_param_value(m, i);
                    break;
                }
            }
            break;
        }

        case MSG_MISSION_REQUEST_LIST: {
            uint8_t mc[MSG_MISSION_COUNT_LEN];
            put_u16(&mc[0], nav->count);
            mc[2] = m->rx_sys;
            mc[3] = m->rx_comp;
            send_frame(m, MSG_MISSION_COUNT, mc, sizeof(mc), MSG_MISSION_COUNT_CRC);
            break;
        }

        case MSG_MISSION_REQUEST: {
            uint16_t seq = get_u16(&p[0]);
            if (seq < nav->count) {
                send_mission_item(m, m->rx_sys, m->rx_comp, &nav->wps[seq]);
            }
            break;
        }

        case MSG_MISSION_CLEAR_ALL:
            nav_clear(nav);
            send_mission_ack(m, m->rx_sys, m->rx_comp, MAV_MISSION_ACCEPTED);
            break;

        case MSG_MISSION_SET_CURRENT: {
            uint16_t seq = get_u16(&p[0]);
            if (seq < nav->count) {
                nav->current_idx = seq;
                nav->mission_complete = 0U;
                mavlink_send_mission_current(m, seq);
            }
            break;
        }

        case MSG_MISSION_COUNT: {
            /* Ground station starts a mission upload; FC requests each WP in order (0..N-1) */
            uint16_t cnt = get_u16(&p[0]);
            if (cnt > NAV_MAX_WAYPOINTS) {
                send_mission_ack(m, m->rx_sys, m->rx_comp, MAV_MISSION_NO_SPACE);
                break;
            }
            nav_clear(nav);
            if (cnt == 0U) {
                send_mission_ack(m, m->rx_sys, m->rx_comp, MAV_MISSION_ACCEPTED);
                break;
            }
            m->uploading_mission = 1U;
            m->expected_wp_count = cnt;
            m->next_wp_seq = 0U;
            m->mission_last_us = now_us;
            send_mission_request(m, m->rx_sys, m->rx_comp, 0U);
            break;
        }

        case MSG_MISSION_ITEM: {
            if (!m->uploading_mission) break;
            float lat_deg = get_f32(&p[16]);
            float lon_deg = get_f32(&p[20]);
            float alt_m   = get_f32(&p[24]);
            uint16_t seq  = get_u16(&p[28]);
            uint16_t cmd  = get_u16(&p[30]);
            uint8_t frame = p[34];

            if (seq == m->next_wp_seq) {
                nav_set_wp(nav, seq, cmd, frame,
                           (int32_t)(lat_deg * 1e7f),
                           (int32_t)(lon_deg * 1e7f),
                           alt_m);
                m->next_wp_seq++;
                m->mission_last_us = now_us;
                if (m->next_wp_seq >= m->expected_wp_count) {
                    m->uploading_mission = 0U;
                    send_mission_ack(m, m->rx_sys, m->rx_comp, MAV_MISSION_ACCEPTED);
                    mavlink_send_statustext(m, 6U, "Mission uploaded OK");
                } else {
                    send_mission_request(m, m->rx_sys, m->rx_comp, m->next_wp_seq);
                }
            }
            break;
        }

        default:
            break;
    }
}

void mavlink_poll(mavlink_t *m, nav_t *nav, uint32_t now_us) {
    /* Stream 1 param per poll call so Mission Planner doesn't overflow serial buffers */
    if (m->sending_params) {
        send_param_value(m, m->param_send_idx++);
        if (m->param_send_idx >= m->param_count) {
            m->sending_params = 0U;
        }
    }

    int raw;
    while ((raw = uart_read_byte(m->uart_id)) >= 0) {
        uint8_t b = (uint8_t)raw;
        switch (m->state) {
            case 0:
                if (b == MAV_STX_V1) m->state = 1U;  /* Wait for MAVLink v1 start byte 0xFE */
                break;
            case 1:
                m->rx_len = b;
                m->state = 2U;
                break;
            case 2:
                m->rx_seq = b;
                m->state = 3U;
                break;
            case 3:
                m->rx_sys = b;
                m->state = 4U;
                break;
            case 4:
                m->rx_comp = b;
                m->state = 5U;
                break;
            case 5:
                m->rx_msgid = b;
                m->rx_idx = 0U;
                m->state = (m->rx_len == 0U) ? 7U : 6U;
                break;
            case 6:
                m->rx_payload[m->rx_idx++] = b;
                if (m->rx_idx >= m->rx_len) m->state = 7U;
                break;
            case 7:
                m->rx_crc_lo = b;
                m->state = 8U;
                break;
            case 8: {
                uint16_t extra = crc_extra_for_id(m->rx_msgid);
                if (extra != 0xFFFFU) {
                    uint16_t crc = 0xFFFFU;
                    crc = crc_accumulate(m->rx_len, crc);
                    crc = crc_accumulate(m->rx_seq, crc);
                    crc = crc_accumulate(m->rx_sys, crc);
                    crc = crc_accumulate(m->rx_comp, crc);
                    crc = crc_accumulate(m->rx_msgid, crc);
                    for (uint8_t i = 0; i < m->rx_len; i++) {
                        crc = crc_accumulate(m->rx_payload[i], crc);
                    }
                    crc = crc_accumulate((uint8_t)extra, crc);
                    uint16_t rx_crc = (uint16_t)m->rx_crc_lo | ((uint16_t)b << 8);
                    if (crc == rx_crc) {
                        handle_msg(m, nav, now_us);
                    }
                }
                m->state = 0U;
                break;
            }
            default:
                m->state = 0U;
                break;
        }
    }
}

void mavlink_send_heartbeat(mavlink_t *m, uint8_t armed, uint32_t mode) {
    uint8_t p[MSG_HEARTBEAT_LEN];
    put_u32(&p[0], mode);
    p[4] = MAV_TYPE_QUADROTOR;
    p[5] = MAV_AUTOPILOT_ARDUPILOT;
    p[6] = (uint8_t)(MAV_MODE_FLAG_CUSTOM_MODE | (armed ? MAV_MODE_FLAG_SAFETY_ARMED : 0U));
    p[7] = armed ? MAV_STATE_ACTIVE : MAV_STATE_STANDBY;
    p[8] = 3U; /* MAVLink version */
    send_frame(m, MSG_HEARTBEAT, p, sizeof(p), MSG_HEARTBEAT_CRC);
}

void mavlink_send_sys_status(mavlink_t *m, uint8_t imu_ok, uint8_t baro_ok, uint8_t gps_ok, uint8_t rc_ok) {
    uint8_t p[MSG_SYS_STATUS_LEN];
    zero_buf(p, sizeof(p));
    /* Bitmask: gyro(0), accel(1), pressure(3), GPS(5), RC(16) */
    uint32_t present = (1U << 0) | (1U << 1) | (1U << 3) | (1U << 5) | (1U << 16);
    uint32_t health = 0U;
    if (imu_ok)  health |= (1U << 0) | (1U << 1);
    if (baro_ok) health |= (1U << 3);
    if (gps_ok)  health |= (1U << 5);
    if (rc_ok)   health |= (1U << 16);
    put_u32(&p[0], present);
    put_u32(&p[4], present);
    put_u32(&p[8], health);
    put_u16(&p[14], 0xFFFFU); /* Battery voltage unknown until ADC wired */
    put_i16(&p[16], -1);      /* Current unknown */
    p[30] = (uint8_t)(-1);
    send_frame(m, MSG_SYS_STATUS, p, sizeof(p), MSG_SYS_STATUS_CRC);
}

void mavlink_send_attitude(mavlink_t *m, uint32_t boot_ms, const attitude_t *att, const mpu6050_t *imu) {
    uint8_t p[MSG_ATTITUDE_LEN];
    put_u32(&p[0], boot_ms);
    put_f32(&p[4],  att->roll_deg  * DEG_TO_RAD);
    put_f32(&p[8],  att->pitch_deg * DEG_TO_RAD);
    put_f32(&p[12], att->yaw_deg   * DEG_TO_RAD);
    put_f32(&p[16], imu->gx_dps * DEG_TO_RAD);
    put_f32(&p[20], imu->gy_dps * DEG_TO_RAD);
    put_f32(&p[24], imu->gz_dps * DEG_TO_RAD);
    send_frame(m, MSG_ATTITUDE, p, sizeof(p), MSG_ATTITUDE_CRC);
}

void mavlink_send_gps(mavlink_t *m, uint32_t boot_ms, const gps_t *gps, const bmp280_t *baro, float heading_deg) {
    uint8_t r[MSG_GPS_RAW_INT_LEN];
    zero_buf(r, sizeof(r));
    put_u32(&r[0], boot_ms * 1000U); /* low 32 bits of time_usec */
    put_i32(&r[8],  gps->lat_e7);
    put_i32(&r[12], gps->lon_e7);
    put_i32(&r[16], gps->alt_mm);
    put_u16(&r[20], gps->hdop_cm);
    put_u16(&r[22], 0xFFFFU);
    put_u16(&r[24], (uint16_t)(gps->speed_mps * 100.0f));
    put_u16(&r[26], (uint16_t)(gps->course_deg * 100.0f));
    r[28] = gps->fix_type;
    r[29] = gps->satellites;
    send_frame(m, MSG_GPS_RAW_INT, r, sizeof(r), MSG_GPS_RAW_INT_CRC);

    uint8_t g[MSG_GLOBAL_POS_INT_LEN];
    zero_buf(g, sizeof(g));
    put_u32(&g[0], boot_ms);
    put_i32(&g[4], gps->lat_e7);
    put_i32(&g[8], gps->lon_e7);
    put_i32(&g[12], gps->alt_mm);
    int32_t rel_mm = baro->healthy ? (int32_t)(baro->rel_alt_filt_m * 1000.0f)
                                   : (gps->has_home ? (gps->alt_mm - gps->home_alt_mm) : 0);
    put_i32(&g[16], rel_mm);
    put_i16(&g[24], (int16_t)(-baro->climb_mps * 100.0f)); /* vz NED (+down) */
    float h = heading_deg;
    while (h < 0.0f) h += 360.0f;
    while (h >= 360.0f) h -= 360.0f;
    put_u16(&g[26], (uint16_t)(h * 100.0f));
    send_frame(m, MSG_GLOBAL_POS_INT, g, sizeof(g), MSG_GLOBAL_POS_INT_CRC);
}

void mavlink_send_vfr_hud(mavlink_t *m, float groundspeed, float alt_m, float climb_mps, int16_t hdg_deg, uint16_t thr_pct) {
    uint8_t p[MSG_VFR_HUD_LEN];
    put_f32(&p[0], 0.0f);
    put_f32(&p[4], groundspeed);
    put_f32(&p[8], alt_m);
    put_f32(&p[12], climb_mps);
    put_i16(&p[16], hdg_deg);
    put_u16(&p[18], thr_pct);
    send_frame(m, MSG_VFR_HUD, p, sizeof(p), MSG_VFR_HUD_CRC);
}

void mavlink_send_rc(mavlink_t *m, uint32_t boot_ms, const rc_rx_t *rx) {
    uint8_t p[MSG_RC_CHANNELS_RAW_LEN];
    zero_buf(p, sizeof(p));
    put_u32(&p[0], boot_ms);
    for (uint8_t i = 0; i < 8U; i++) {
        put_u16(&p[4 + i * 2], rx->ch[i]);
    }
    p[20] = 0U;
    p[21] = rx->has_frame ? 255U : 0U;
    send_frame(m, MSG_RC_CHANNELS_RAW, p, sizeof(p), MSG_RC_CHANNELS_RAW_CRC);
}

void mavlink_send_servo(mavlink_t *m, uint32_t boot_ms, const motor_outputs_t *mot) {
    uint8_t p[MSG_SERVO_OUTPUT_RAW_LEN];
    zero_buf(p, sizeof(p));
    put_u32(&p[0], boot_ms * 1000U);
    for (uint8_t i = 0; i < 4U; i++) {
        put_u16(&p[4 + i * 2], mot->m[i]);
    }
    p[20] = 0U;
    send_frame(m, MSG_SERVO_OUTPUT_RAW, p, sizeof(p), MSG_SERVO_OUTPUT_RAW_CRC);
}

void mavlink_send_statustext(mavlink_t *m, uint8_t severity, const char *text) {
    uint8_t p[MSG_STATUSTEXT_LEN];
    zero_buf(p, sizeof(p));
    p[0] = severity;
    for (uint8_t i = 0; i < 50U && text[i]; i++) {
        p[1 + i] = (uint8_t)text[i];
    }
    send_frame(m, MSG_STATUSTEXT, p, sizeof(p), MSG_STATUSTEXT_CRC);
}

void mavlink_send_mission_current(mavlink_t *m, uint16_t seq) {
    uint8_t p[MSG_MISSION_CURRENT_LEN];
    put_u16(&p[0], seq);
    send_frame(m, MSG_MISSION_CURRENT, p, sizeof(p), MSG_MISSION_CURRENT_CRC);
}

void mavlink_send_mission_reached(mavlink_t *m, uint16_t seq) {
    uint8_t p[MSG_MISSION_REACHED_LEN];
    put_u16(&p[0], seq);
    send_frame(m, MSG_MISSION_ITEM_REACHED, p, sizeof(p), MSG_MISSION_REACHED_CRC);
}

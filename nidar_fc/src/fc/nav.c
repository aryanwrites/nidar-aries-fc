/* ============================================================================
 * nav.c - GPS waypoint navigation engine (AUTO / LOITER / RTL modes).
 * Converts current vs. target latitude/longitude into North/East meters,
 * distance, and bearing, then outputs gentle body-frame Roll/Pitch tilt angles
 * (clamped to max_tilt_deg) and advances waypoints when inside wp_radius_m.
 * ============================================================================ */

#include "nav.h"

#define PI_F        3.14159265f
#define DEG_TO_RAD  0.01745329f
#define RAD_TO_DEG  57.2957795f

/* Small-angle trig helpers (compact, no libm) */
static float fast_sqrtf(float x) {
    if (x <= 0.0f) return 0.0f;
    float g = (x > 1.0f) ? x * 0.5f : 1.0f;
    for (int i = 0; i < 6; i++) g = 0.5f * (g + x / g);
    return g;
}

static float wrap_pi(float a) {
    while (a >  PI_F) a -= 2.0f * PI_F;
    while (a < -PI_F) a += 2.0f * PI_F;
    return a;
}

static float fast_sinf(float x) {
    x = wrap_pi(x);
    float x2 = x * x;
    return x * (1.0f - x2 * (0.16666667f - x2 * 0.00833333f));
}

static float fast_cosf(float x) {
    return fast_sinf(x + PI_F * 0.5f);
}

static float fast_atan2f(float y, float x) {
    float ay = (y < 0.0f) ? -y : y;
    float ax = (x < 0.0f) ? -x : x;
    if (ax < 1e-6f && ay < 1e-6f) return 0.0f;
    float r, a;
    if (ax >= ay) {
        r = y / x;
        a = r * (0.97239411f - 0.19194795f * r * r);
        if (x < 0.0f) a += (y >= 0.0f) ? PI_F : -PI_F;
    } else {
        r = x / y;
        float t = r * (0.97239411f - 0.19194795f * r * r);
        a = ((y >= 0.0f) ? (PI_F * 0.5f) : (-PI_F * 0.5f)) - t;
    }
    return a;
}

static float clampf(float x, float lo, float hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

void nav_init(nav_t *nav) {
    nav_clear(nav);
    nav->wp_radius_m = 2.5f;
    nav->max_tilt_deg = 12.0f;
}

void nav_clear(nav_t *nav) {
    nav->count = 0U;
    nav->current_idx = 0U;
    nav->mission_complete = 0U;
    nav->reached_flag = 0U;
    nav->reached_seq = 0U;
    nav->dist_m = 0.0f;
    nav->bearing_deg = 0.0f;
    nav->cmd_roll_deg = 0.0f;
    nav->cmd_pitch_deg = 0.0f;
    nav->cmd_alt_m = 0.0f;
}

uint8_t nav_set_wp(nav_t *nav, uint16_t idx, uint16_t cmd, uint8_t frame,
                   int32_t lat_e7, int32_t lon_e7, float alt_m) {
    if (idx >= NAV_MAX_WAYPOINTS) return 0U;
    nav->wps[idx].seq = idx;
    nav->wps[idx].command = cmd;
    nav->wps[idx].frame = frame;
    nav->wps[idx].lat_e7 = lat_e7;
    nav->wps[idx].lon_e7 = lon_e7;
    nav->wps[idx].alt_m = alt_m;
    if (idx + 1U > nav->count) {
        nav->count = (uint16_t)(idx + 1U);
    }
    return 1U;
}

/* Computes NED error, distance, bearing, and gentle body-frame roll/pitch tilt targets. */
void nav_update(nav_t *nav,
                int32_t cur_lat_e7, int32_t cur_lon_e7,
                float heading_deg,
                int32_t target_lat_e7, int32_t target_lon_e7, float target_alt_m,
                uint8_t advance_wp) {
    /* 1 deg latitude ≈ 111,319.5 m -> 1e-7 deg ≈ 0.01113195 m */
    float lat_rad = ((float)cur_lat_e7 * 1e-7f) * DEG_TO_RAD;
    float north_m = (float)(target_lat_e7 - cur_lat_e7) * 0.01113195f;
    float east_m  = (float)(target_lon_e7 - cur_lon_e7) * 0.01113195f * fast_cosf(lat_rad);

    nav->dist_m = fast_sqrtf(north_m * north_m + east_m * east_m);
    float brg = fast_atan2f(east_m, north_m) * RAD_TO_DEG;
    if (brg < 0.0f) brg += 360.0f;
    nav->bearing_deg = brg;
    nav->cmd_alt_m = target_alt_m;

    /* Simple proportional position -> tilt target, rotated into body frame */
    float gain = 1.2f; /* deg tilt per meter error */
    float rel_rad = (brg - heading_deg) * DEG_TO_RAD;
    float tilt = clampf(nav->dist_m * gain, 0.0f, nav->max_tilt_deg);

    /* Forward = -pitch (nose down moves forward), Right = +roll */
    nav->cmd_pitch_deg = -tilt * fast_cosf(rel_rad);
    nav->cmd_roll_deg  =  tilt * fast_sinf(rel_rad);

    if (advance_wp && nav->count > 0U && nav->dist_m <= nav->wp_radius_m) {
        /* Inside waypoint acceptance circle -> notify GCS and move to next WP */
        nav->reached_flag = 1U;
        nav->reached_seq = nav->current_idx;
        if (nav->current_idx + 1U < nav->count) {
            nav->current_idx++;
        } else {
            nav->mission_complete = 1U;
        }
    }
}

/* ============================================================================
 * nav.h - Waypoint storage (up to 32 WPs) and GPS navigation controller API.
 * Used by Mission Planner flight plans in AUTO, LOITER, and RTL modes.
 * ============================================================================ */

#ifndef FC_NAV_H
#define FC_NAV_H

#include <stdint.h>

#define NAV_MAX_WAYPOINTS 32U

typedef struct {
    uint16_t seq;
    uint16_t command;  /* MAV_CMD (e.g. 16 = NAV_WAYPOINT, 20 = RTL, 21 = LAND, 22 = TAKEOFF) */
    uint8_t  frame;
    int32_t  lat_e7;
    int32_t  lon_e7;
    float    alt_m;    /* Relative altitude (m) */
} nav_wp_t;

typedef struct {
    nav_wp_t wps[NAV_MAX_WAYPOINTS];
    uint16_t count;
    uint16_t current_idx;
    uint8_t  mission_complete;
    uint8_t  reached_flag;
    uint16_t reached_seq;

    float    dist_m;
    float    bearing_deg;
    float    wp_radius_m;
    float    max_tilt_deg;

    /* Computed body-frame tilt targets (deg) */
    float    cmd_roll_deg;
    float    cmd_pitch_deg;
    float    cmd_alt_m;
} nav_t;

void    nav_init(nav_t *nav);
void    nav_clear(nav_t *nav);
uint8_t nav_set_wp(nav_t *nav, uint16_t idx, uint16_t cmd, uint8_t frame,
                   int32_t lat_e7, int32_t lon_e7, float alt_m);
void    nav_update(nav_t *nav,
                   int32_t cur_lat_e7, int32_t cur_lon_e7,
                   float heading_deg,
                   int32_t target_lat_e7, int32_t target_lon_e7, float target_alt_m,
                   uint8_t advance_wp);

#endif /* FC_NAV_H */

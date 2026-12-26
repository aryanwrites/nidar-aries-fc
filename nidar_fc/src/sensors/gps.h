/* ============================================================================
 * gps.h - Data types and interface for NMEA GPS receiver on UART2.
 * Stores coordinates as integer deg * 1e7 (exact precision, MAVLink format).
 * ============================================================================ */

#ifndef FC_GPS_H
#define FC_GPS_H

#include <stdint.h>

typedef struct {
    uint8_t  uart_id;
    char     line[96];
    uint8_t  len;
    uint8_t  in_sentence;

    uint8_t  fix_type;     /* 0=no fix, 1=no fix, 2=2D, 3=3D (MAVLink style) */
    uint8_t  satellites;
    int32_t  lat_e7;       /* Degrees * 1e7 */
    int32_t  lon_e7;       /* Degrees * 1e7 */
    int32_t  alt_mm;       /* MSL altitude (mm) */
    float    speed_mps;    /* Ground speed (m/s) */
    float    course_deg;   /* Course over ground (deg, 0..360) */
    uint16_t hdop_cm;      /* HDOP * 100 */

    uint8_t  has_home;
    int32_t  home_lat_e7;
    int32_t  home_lon_e7;
    int32_t  home_alt_mm;

    uint32_t last_fix_us;
    uint32_t sentences_ok;
} gps_t;

void    gps_init(gps_t *gps, uint8_t uart_id);
void    gps_poll(gps_t *gps, uint32_t now_us);
uint8_t gps_has_fix(const gps_t *gps, uint32_t now_us);
void    gps_set_home_here(gps_t *gps);

#endif /* FC_GPS_H */

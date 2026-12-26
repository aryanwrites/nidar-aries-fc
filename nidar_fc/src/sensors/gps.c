/* ============================================================================
 * gps.c - Non-blocking NMEA GPS parser for UART2 (u-blox NEO-6M/M8N, etc.).
 * Validates '*' XOR checksums, parses $GNGGA/$GPGGA (position/fix/sats/alt)
 * and $GNRMC/$GPRMC (ground speed/course), and auto-sets home on first 3D fix.
 * ============================================================================ */

#include "gps.h"
#include "../drivers/uart.h"

void gps_init(gps_t *gps, uint8_t uart_id) {
    gps->uart_id = uart_id;
    gps->len = 0U;
    gps->in_sentence = 0U;
    gps->fix_type = 0U;
    gps->satellites = 0U;
    gps->lat_e7 = 0;
    gps->lon_e7 = 0;
    gps->alt_mm = 0;
    gps->speed_mps = 0.0f;
    gps->course_deg = 0.0f;
    gps->hdop_cm = 9999U;
    gps->has_home = 0U;
    gps->home_lat_e7 = 0;
    gps->home_lon_e7 = 0;
    gps->home_alt_mm = 0;
    gps->last_fix_us = 0U;
    gps->sentences_ok = 0U;
}

static int hex_val(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

/* Verifies NMEA sentence integrity by XORing all bytes between '$' and '*' */
static int nmea_checksum_ok(const char *s, uint8_t len) {
    if (len < 4U || s[0] != '$') return 0;
    uint8_t calc = 0U;
    uint8_t i = 1U;
    while (i < len && s[i] != '*') {
        calc ^= (uint8_t)s[i++];
    }
    if (i + 2U >= len || s[i] != '*') return 0;
    int hi = hex_val(s[i + 1U]);
    int lo = hex_val(s[i + 2U]);
    if (hi < 0 || lo < 0) return 0;
    return (calc == (uint8_t)((hi << 4) | lo));
}

static int split_fields(char *s, char *fields[], int max_fields) {
    int n = 0;
    fields[n++] = s;
    for (; *s && n < max_fields; s++) {
        if (*s == ',' || *s == '*') {
            *s = '\0';
            fields[n++] = s + 1;
        }
    }
    return n;
}

static int32_t parse_int(const char *s) {
    int neg = 0;
    if (*s == '-') { neg = 1; s++; }
    int32_t v = 0;
    while (*s >= '0' && *s <= '9') {
        v = v * 10 + (*s - '0');
        s++;
    }
    return neg ? -v : v;
}

static float parse_float(const char *s) {
    int neg = 0;
    if (*s == '-') { neg = 1; s++; }
    float v = 0.0f;
    while (*s >= '0' && *s <= '9') {
        v = v * 10.0f + (float)(*s - '0');
        s++;
    }
    if (*s == '.') {
        s++;
        float frac = 0.1f;
        while (*s >= '0' && *s <= '9') {
            v += (float)(*s - '0') * frac;
            frac *= 0.1f;
            s++;
        }
    }
    return neg ? -v : v;
}

/* Converts NMEA ddmm.mmmm or dddmm.mmmm directly to deg * 1e7 without losing precision */
static int32_t parse_nmea_coord_e7(const char *s, char hemi) {
    if (!s || !*s) return 0;
    const char *dot = s;
    while (*dot && *dot != '.') dot++;
    int int_digits = (int)(dot - s);
    if (int_digits < 3) return 0;

    int deg_digits = int_digits - 2;
    int32_t deg = 0;
    for (int i = 0; i < deg_digits; i++) {
        deg = deg * 10 + (s[i] - '0');
    }

    int32_t min_whole = (s[deg_digits] - '0') * 10 + (s[deg_digits + 1] - '0');
    int32_t min_frac_e5 = 0;
    if (*dot == '.') {
        const char *p = dot + 1;
        int scale = 10000;
        while (*p >= '0' && *p <= '9' && scale > 0) {
            min_frac_e5 += (*p - '0') * scale;
            scale /= 10;
            p++;
        }
    }
    /* Split minutes into whole + 5 fractional digits, then convert to deg * 1e7 */
    int32_t min_e5 = min_whole * 100000 + min_frac_e5;
    int32_t deg_frac_e7 = (int32_t)(((int64_t)min_e5 * 100) / 60);  /* 64-bit avoids overflow */
    int32_t res = deg * 10000000 + deg_frac_e7;
    if (hemi == 'S' || hemi == 'W') res = -res;  /* South and West are negative */
    return res;
}

static void parse_sentence(gps_t *gps, uint32_t now_us) {
    if (!nmea_checksum_ok(gps->line, gps->len)) return;

    char *f[16];
    int nf = split_fields(gps->line, f, 16);
    if (nf < 6) return;

    const char *type = f[0] + 3; /* Skip "$GP" / "$GN" */
    if (type[0] == 'G' && type[1] == 'G' && type[2] == 'A' && nf >= 10) {
        uint8_t fix_q = (uint8_t)parse_int(f[6]);
        gps->satellites = (uint8_t)parse_int(f[7]);
        gps->hdop_cm = (uint16_t)(parse_float(f[8]) * 100.0f);
        if (fix_q > 0U && f[2][0] && f[4][0]) {
            gps->lat_e7 = parse_nmea_coord_e7(f[2], f[3][0]);
            gps->lon_e7 = parse_nmea_coord_e7(f[4], f[5][0]);
            gps->alt_mm = (int32_t)(parse_float(f[9]) * 1000.0f);
            gps->fix_type = (gps->satellites >= 4U) ? 3U : 2U;
            gps->last_fix_us = now_us;
            gps->sentences_ok++;
            if (!gps->has_home && gps->fix_type == 3U && gps->satellites >= 6U) {
                gps_set_home_here(gps);
            }
        } else {
            gps->fix_type = 1U;
        }
    } else if (type[0] == 'R' && type[1] == 'M' && type[2] == 'C' && nf >= 9) {
        if (f[2][0] == 'A') {
            /* 1 knot = 0.514444 m/s */
            gps->speed_mps = parse_float(f[7]) * 0.514444f;
            if (f[8][0]) gps->course_deg = parse_float(f[8]);
            gps->last_fix_us = now_us;
            gps->sentences_ok++;
        }
    }
}

void gps_poll(gps_t *gps, uint32_t now_us) {
    int raw;
    while ((raw = uart_read_byte(gps->uart_id)) >= 0) {
        char c = (char)raw;
        if (c == '$') {
            gps->len = 0U;
            gps->in_sentence = 1U;
            gps->line[gps->len++] = c;
            continue;
        }
        if (!gps->in_sentence) continue;
        if (c == '\r' || c == '\n') {
            if (gps->len < sizeof(gps->line)) {
                gps->line[gps->len] = '\0';
                parse_sentence(gps, now_us);
            }
            gps->in_sentence = 0U;
            gps->len = 0U;
        } else if (gps->len < (sizeof(gps->line) - 1U)) {
            gps->line[gps->len++] = c;
        } else {
            gps->in_sentence = 0U;
            gps->len = 0U;
        }
    }
}

/* Returns 1 only if we have at least a 2D fix received within the last 2 seconds */
uint8_t gps_has_fix(const gps_t *gps, uint32_t now_us) {
    if (gps->fix_type < 2U) return 0U;
    return ((uint32_t)(now_us - gps->last_fix_us) < 2000000U) ? 1U : 0U;
}

/* Latches current GPS coordinates as the RTL (Return-To-Launch) home point */
void gps_set_home_here(gps_t *gps) {
    gps->home_lat_e7 = gps->lat_e7;
    gps->home_lon_e7 = gps->lon_e7;
    gps->home_alt_mm = gps->alt_mm;
    gps->has_home = 1U;
}

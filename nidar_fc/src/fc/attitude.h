/* ============================================================================
 * attitude.h - Data types and interface for Roll/Pitch/Yaw angle estimation.
 * ============================================================================ */

#ifndef FC_ATTITUDE_H
#define FC_ATTITUDE_H

typedef struct {
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
} attitude_t;

void attitude_init(attitude_t *att);
void attitude_update(attitude_t *att,
                     float gx_dps, float gy_dps, float gz_dps,
                     float ax_g,   float ay_g,   float az_g,
                     float dt_s);

#endif /* FC_ATTITUDE_H */

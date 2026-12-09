#include "tilt_filter.h"

#include <math.h>

#define RAD_TO_DEG 57.29578f

/* Hızlı harekette ölçülen ivme yerçekiminden sapar; o anda ivmeölçere güvenme. */
#define ACCEL_MIN_G2 (0.7f * 0.7f)
#define ACCEL_MAX_G2 (1.3f * 1.3f)

void tilt_filter_init(tilt_filter_t *f, float tau_s)
{
    f->roll_deg = 0.0f;
    f->pitch_deg = 0.0f;
    f->tau_s = tau_s;
    f->initialized = false;
}

void tilt_filter_update(tilt_filter_t *f, float ax_g, float ay_g, float az_g,
                        float gx_dps, float gy_dps, float dt_s)
{
    const float norm2 = ax_g * ax_g + ay_g * ay_g + az_g * az_g;
    const float accel_roll = atan2f(ay_g, az_g) * RAD_TO_DEG;
    const float accel_pitch =
        atan2f(-ax_g, sqrtf(ay_g * ay_g + az_g * az_g)) * RAD_TO_DEG;

    if (!f->initialized) {
        f->roll_deg = accel_roll;
        f->pitch_deg = accel_pitch;
        f->initialized = true;
        return;
    }

    f->roll_deg += gx_dps * dt_s;
    f->pitch_deg += gy_dps * dt_s;

    if (norm2 >= ACCEL_MIN_G2 && norm2 <= ACCEL_MAX_G2) {
        const float alpha = f->tau_s / (f->tau_s + dt_s);
        f->roll_deg = alpha * f->roll_deg + (1.0f - alpha) * accel_roll;
        f->pitch_deg = alpha * f->pitch_deg + (1.0f - alpha) * accel_pitch;
    }
}

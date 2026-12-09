#include "madgwick.h"

#include <math.h>

#define DEG_TO_RAD 0.017453293f
#define RAD_TO_DEG 57.29578f

/* Hızlı harekette ölçülen ivme yerçekiminden sapar; o anda ivmeölçere güvenme. */
#define ACCEL_MIN_G2 (0.7f * 0.7f)
#define ACCEL_MAX_G2 (1.3f * 1.3f)

void madgwick_init(madgwick_t *f, float beta)
{
    f->q0 = 1.0f;
    f->q1 = 0.0f;
    f->q2 = 0.0f;
    f->q3 = 0.0f;
    f->beta = beta;
    f->roll_deg = 0.0f;
    f->pitch_deg = 0.0f;
    f->initialized = false;
}

/* İlk örnekte yönelimi ivmeölçerden başlatır; uzun yakınsama süresi olmaz. */
static void init_from_accel(madgwick_t *f, float ax, float ay, float az)
{
    const float half_roll = 0.5f * atan2f(ay, az);
    const float half_pitch = 0.5f * atan2f(-ax, sqrtf(ay * ay + az * az));
    const float cr = cosf(half_roll);
    const float sr = sinf(half_roll);
    const float cp = cosf(half_pitch);
    const float sp = sinf(half_pitch);

    f->q0 = cr * cp;
    f->q1 = sr * cp;
    f->q2 = cr * sp;
    f->q3 = -sr * sp;
}

static void update_angles(madgwick_t *f)
{
    const float q0 = f->q0;
    const float q1 = f->q1;
    const float q2 = f->q2;
    const float q3 = f->q3;
    float sin_pitch = 2.0f * (q0 * q2 - q3 * q1);

    if (sin_pitch > 1.0f) {
        sin_pitch = 1.0f;
    } else if (sin_pitch < -1.0f) {
        sin_pitch = -1.0f;
    }
    f->roll_deg = atan2f(2.0f * (q0 * q1 + q2 * q3), 1.0f - 2.0f * (q1 * q1 + q2 * q2)) * RAD_TO_DEG;
    f->pitch_deg = asinf(sin_pitch) * RAD_TO_DEG;
}

void madgwick_update(madgwick_t *f, float ax_g, float ay_g, float az_g, float gx_dps, float gy_dps,
                     float gz_dps, float dt_s)
{
    const float norm2 = ax_g * ax_g + ay_g * ay_g + az_g * az_g;

    if (!f->initialized) {
        if (norm2 > 0.0f) {
            init_from_accel(f, ax_g, ay_g, az_g);
            update_angles(f);
            f->initialized = true;
        }
        return;
    }

    const float q0 = f->q0;
    const float q1 = f->q1;
    const float q2 = f->q2;
    const float q3 = f->q3;
    const float gx = gx_dps * DEG_TO_RAD;
    const float gy = gy_dps * DEG_TO_RAD;
    const float gz = gz_dps * DEG_TO_RAD;

    /* Jiroskoptan gelen quaternion türevi */
    float dq0 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
    float dq1 = 0.5f * (q0 * gx + q2 * gz - q3 * gy);
    float dq2 = 0.5f * (q0 * gy - q1 * gz + q3 * gx);
    float dq3 = 0.5f * (q0 * gz + q1 * gy - q2 * gx);

    if (norm2 >= ACCEL_MIN_G2 && norm2 <= ACCEL_MAX_G2) {
        const float inv_norm = 1.0f / sqrtf(norm2);
        const float ax = ax_g * inv_norm;
        const float ay = ay_g * inv_norm;
        const float az = az_g * inv_norm;

        /* Yerçekimi hatasını azaltan gradyan iniş adımı */
        const float s0 = 4.0f * q0 * q2 * q2 + 2.0f * q2 * ax + 4.0f * q0 * q1 * q1 - 2.0f * q1 * ay;
        const float s1 = 4.0f * q1 * q3 * q3 - 2.0f * q3 * ax + 4.0f * q0 * q0 * q1 - 2.0f * q0 * ay -
                         4.0f * q1 + 8.0f * q1 * q1 * q1 + 8.0f * q1 * q2 * q2 + 4.0f * q1 * az;
        const float s2 = 4.0f * q0 * q0 * q2 + 2.0f * q0 * ax + 4.0f * q2 * q3 * q3 - 2.0f * q3 * ay -
                         4.0f * q2 + 8.0f * q2 * q1 * q1 + 8.0f * q2 * q2 * q2 + 4.0f * q2 * az;
        const float s3 = 4.0f * q1 * q1 * q3 - 2.0f * q1 * ax + 4.0f * q2 * q2 * q3 - 2.0f * q2 * ay;
        const float step_norm2 = s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3;

        if (step_norm2 > 1e-12f) {
            const float scale = f->beta / sqrtf(step_norm2);
            dq0 -= scale * s0;
            dq1 -= scale * s1;
            dq2 -= scale * s2;
            dq3 -= scale * s3;
        }
    }

    const float n0 = q0 + dq0 * dt_s;
    const float n1 = q1 + dq1 * dt_s;
    const float n2 = q2 + dq2 * dt_s;
    const float n3 = q3 + dq3 * dt_s;
    const float inv_q = 1.0f / sqrtf(n0 * n0 + n1 * n1 + n2 * n2 + n3 * n3);

    f->q0 = n0 * inv_q;
    f->q1 = n1 * inv_q;
    f->q2 = n2 * inv_q;
    f->q3 = n3 * inv_q;
    update_angles(f);
}

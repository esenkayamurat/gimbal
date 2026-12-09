/* Madgwick yönelim filtresi (yalnız ivmeölçer + jiroskop).
 * Kaynak: S. O. H. Madgwick, "An efficient orientation filter for inertial and
 * inertial/magnetic sensor arrays", 2010. Manyetometre olmadığından yaw kayar;
 * bu projede yalnızca roll ve pitch kullanılır.
 * Birimler: ivme g, açısal hız derece/sn, açı derece, süre saniye. */
#ifndef MADGWICK_H
#define MADGWICK_H

#include <stdbool.h>

typedef struct {
    float q0;
    float q1;
    float q2;
    float q3;
    float beta; /* büyük beta: ivmeölçere daha çok güven */
    float roll_deg;
    float pitch_deg;
    bool initialized;
} madgwick_t;

void madgwick_init(madgwick_t *f, float beta);

void madgwick_update(madgwick_t *f, float ax_g, float ay_g, float az_g, float gx_dps, float gy_dps,
                     float gz_dps, float dt_s);

#endif

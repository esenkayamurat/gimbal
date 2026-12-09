/* Tamamlayıcı filtre: ivmeölçer ve jiroskoptan roll/pitch açısı kestirir.
 * Eksenler: roll = X ekseni etrafında, pitch = Y ekseni etrafında.
 * Birimler: ivme g, açısal hız derece/sn, açı derece, süre saniye. */
#ifndef TILT_FILTER_H
#define TILT_FILTER_H

#include <stdbool.h>

typedef struct {
    float roll_deg;
    float pitch_deg;
    float tau_s; /* büyük tau: jiroskoba daha çok güven */
    bool initialized;
} tilt_filter_t;

void tilt_filter_init(tilt_filter_t *f, float tau_s);

void tilt_filter_update(tilt_filter_t *f, float ax_g, float ay_g, float az_g,
                        float gx_dps, float gy_dps, float dt_s);

#endif

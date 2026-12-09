/* Karta ve düzeneğe özel ayarlar. Donanım gelince README'deki devreye alma adımlarıyla
 * doldurulur; varsayılanlar gerçek düzenekte ölçülmemiştir. */
#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

#include "../core/controller.h"

/* Servo ayarı: orta konum (µs), derece başına darbe (µs) ve yön (+1 / -1).
 * Yön yanlışsa kontrol kararsız olur; ilk çalıştırmadan önce mutlaka doğrulayın. */
typedef struct {
    float center_us;
    float us_per_deg;
    float direction;
} board_servo_t;

#define BOARD_SERVO_ROLL {1500.0f, 11.11f, 1.0f}
/* Pitch yönü test edildi (2026-11-28): +1'de komut -45° iken pitch artıyordu. */
#define BOARD_SERVO_PITCH {1500.0f, 11.11f, -1.0f}
#define BOARD_SERVO_SHAKE {1500.0f, 11.11f, 1.0f}

/* IMU montajı: kod roll = X etrafında, pitch = Y etrafında kabul eder.
 * Her eksen için ham eksen numarası (0=X, 1=Y, 2=Z) ve işaret verilir.
 * Eksen takımı sağ el kuralına uymalıdır; aksi halde Madgwick yanlış sonuç verir. */
typedef struct {
    unsigned char axis[3];
    float sign[3];
} board_imu_mount_t;

/* Platform dik duruyor (kamera gibi öne bakar): ham +X yukarı, ham +Z öne (ölçüldü 2026-11-28).
 * X = +Z (ileri), Y = -Y, Z = +X (yukarı); determinant +1. */
#define BOARD_MOUNT_PLATFORM {{2, 1, 0}, {1.0f, -1.0f, 1.0f}}
/* Taban IMU'su kare tabanın arka yüzünde dik: çip arkaya, ham +Y yukarı (ölçüldü 2026-11-28).
 * X = -Z (ileri), Y = -X, Z = +Y (yukarı); determinant +1. */
#define BOARD_MOUNT_BASE {{2, 0, 1}, {-1.0f, -1.0f, 1.0f}}

/* Kontrol başlangıç değerleri groundstation/server.py DEFAULT_SETTINGS ile aynı olmalı. */
/* τ = 30 ms gerçek düzenekte ölçülerek seçildi (2026-11-29, olcumler/tau_*.csv); benzetimin önerisi 65 ms idi. */
#define BOARD_DEFAULT_GAINS {1.0f, 8.0f, 0.0f, 0.030f, 45.0f}

#endif

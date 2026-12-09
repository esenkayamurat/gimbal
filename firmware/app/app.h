/* Uygulama katmanı: modlar, komutlar, kalibrasyon, hata yönetimi, sarsıntı üreteci, telemetri.
 * Donanım çağrısı içermez: aynı kod hem STM32'de hem sanal düzenekte çalışır. */
#ifndef APP_H
#define APP_H

#include <stdbool.h>
#include <stdint.h>

#include "../core/byte_ring.h"
#include "../core/controller.h"
#include "../core/madgwick.h"
#include "../core/protocol.h"
#include "../core/tilt_filter.h"

#define APP_DT_S 0.002f
#define APP_CALIBRATION_STEPS 1000u /* 2 sn */
#define APP_TELEMETRY_DIVIDER 2u    /* 250 Hz */
#define APP_FAULT_MISSES 10u        /* üst üste 20 ms okunamayan IMU */
#define APP_RECOVERY_STEPS 250u     /* 500 ms sağlıklı okuma */
#define APP_CALIBRATION_MAX_DPS 20.0f
#define APP_SHAKE_RAMP_DPS 5.0f
#define APP_CENTERING_DPS 120.0f
#define APP_FILTER_TAU_S 0.5f
#define APP_MADGWICK_BETA 0.033f /* sim/filter_compare.c ile seçildi; donanımda doğrulanacak */

enum { APP_IMU_PLATFORM = 0, APP_IMU_BASE = 1, APP_IMU_COUNT = 2 };

enum {
    APP_LED_GREEN = 1u << 0,
    APP_LED_ORANGE = 1u << 1,
    APP_LED_RED = 1u << 2,
    APP_LED_BLUE = 1u << 3
};

typedef struct {
    float ax_g;
    float ay_g;
    float az_g;
    float gx_dps;
    float gy_dps;
    float gz_dps;
    bool valid;
} app_imu_t;

typedef struct {
    float roll_deg;
    float pitch_deg;
    float shake_deg;
} app_output_t;

/* Serbest çalışan çevrim sayacı; ölçüm yapılmayacaksa NULL. */
typedef uint32_t (*app_cycle_counter_t)(void);

typedef struct {
    uint8_t mode;
    uint8_t filter_kind;
    uint8_t sticky_flags;
    uint8_t pending_flags; /* bir sonraki telemetriye kadar saklanır */
    uint32_t step;

    tilt_filter_t filter[APP_IMU_COUNT];
    madgwick_t madgwick[APP_IMU_COUNT];
    app_cycle_counter_t cycle_counter;
    uint16_t comp_cycles;
    uint16_t madgwick_cycles;
    controller_t controller;
    float gyro_bias_x[APP_IMU_COUNT];
    float gyro_bias_y[APP_IMU_COUNT];
    float gyro_bias_z[APP_IMU_COUNT];
    float gyro_sum_x[APP_IMU_COUNT];
    float gyro_sum_y[APP_IMU_COUNT];
    float gyro_sum_z[APP_IMU_COUNT];
    float base_accel_sum[3];
    float base_offset_deg[2]; /* kalibrasyondaki taban duruşu; montaj sapmasını siler */
    uint32_t calibration_count;
    uint32_t misses[APP_IMU_COUNT];
    uint32_t healthy_steps;
    ctrl_motion_t motion[APP_IMU_COUNT][2];

    float ref_deg[2];
    float output_deg[2];
    float shake_target_deg;
    float shake_amp_deg;
    float shake_freq_hz;
    float shake_phase_rad;
    float shake_deg;

    proto_parser_t parser;
    uint16_t tx_seq;
    uint32_t tx_dropped;
    byte_ring_t tx;
} app_t;

void app_init(app_t *a, const ctrl_gains_t *gains, uint8_t initial_flags);

/* Filtre sürelerinin ölçülmesi için isteğe bağlı sayaç (STM32'de DWT). */
void app_set_cycle_counter(app_t *a, app_cycle_counter_t counter);

/* Yer istasyonundan gelen baytları işler. */
void app_rx(app_t *a, const uint8_t *data, size_t length);

/* Kart üzerindeki butona basıldı: PARK -> FB -> FB+FF -> KAPALI -> PARK. */
void app_button(app_t *a);

/* Kontrol döngüsünün bir adımı (2 ms). */
void app_step(app_t *a, const app_imu_t imu[APP_IMU_COUNT], uint16_t loop_us, bool overrun,
              app_output_t *out);

uint8_t app_leds(const app_t *a);

#endif

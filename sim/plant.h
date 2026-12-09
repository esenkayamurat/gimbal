/* Sanal düzenek: sarsıntı tablası, iki servo ve iki IMU modeli.
 * Parametreler tahminidir; donanım gelince ölçülerek güncellenmelidir. */
#ifndef PLANT_H
#define PLANT_H

#include <stdint.h>

#include "../firmware/app/app.h"
#include "../firmware/core/controller.h"
#include "../firmware/core/tilt_filter.h"

#define SIM_DT_S 0.002f
#define SIM_SERVO_DIVIDER 10 /* 500 Hz döngü, 50 Hz servo komutu */

typedef struct {
    float tau_s;      /* servo tepki süresi */
    float rate_dps;   /* servo hız sınırı */
    float gain;       /* komut/gerçek açı oranı */
    float deadband_deg;
    float gyro_noise_dps;
    float gyro_bias_dps; /* kalibrasyondan kalan sapma */
    float accel_noise_g;
    float shake_amp_deg;
    float shake_freq_hz;
    float lever_arm_m; /* IMU'nun dönme eksenine uzaklığı */
} plant_params_t;

typedef struct {
    float pos_deg;
    float rate_dps;
    float held_cmd_deg;
} servo_model_t;

typedef struct {
    plant_params_t params;
    uint32_t step;
    uint32_t rng;
    float phase_rad;
    float base_angle_deg;
    float base_rate_dps;
    float prev_rel_rate_dps;
    servo_model_t servo[2];
    servo_model_t shake_servo;
    float prev_base_rate_dps;
    tilt_filter_t filter_platform;
    tilt_filter_t filter_base;
    controller_t ctrl;
    float cmd_deg[2];
    ctrl_motion_t est_platform[2];
    ctrl_motion_t est_base[2];
} sim_t;

plant_params_t plant_default_params(void);
void sim_init(sim_t *s, const plant_params_t *params, const ctrl_gains_t *gains, uint32_t seed);

/* 2 ms ilerletir: IMU okuma -> füzyon -> kontrol -> servo. */
void sim_step(sim_t *s, ctrl_mode_t mode, float ref_roll_deg, float ref_pitch_deg);

/* Düzeneği 2 ms ilerletir ve IMU okumalarını üretir; kontrol dışarıdadır (app katmanı).
 * Taban hareketi shake_deg komutundan, sarsıntı servosu modeli üzerinden hesaplanır. */
void plant_advance(sim_t *s, float cmd_roll_deg, float cmd_pitch_deg, float cmd_shake_deg,
                   app_imu_t imu[APP_IMU_COUNT]);

/* Verilen hareket için gürültülü IMU örneği üretir. Geometri gimbal gibidir: dış eksen roll,
 * iç eksen pitch; pitch varken roll hareketi X ve Z jiroskoplarına bölünür. */
void plant_imu_sample(sim_t *s, float roll_deg, float roll_rate_dps, float roll_acc_dps2,
                      float pitch_deg, float pitch_rate_dps, app_imu_t *out);

float sim_true_platform_roll(const sim_t *s);
float sim_true_platform_pitch(const sim_t *s);

#endif

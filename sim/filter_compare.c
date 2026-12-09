/* Tamamlayıcı filtre ile Madgwick'i aynı sanal IMU verisiyle, bilinen gerçek açıya göre
 * karşılaştırır. Sonuçlar modele bağlıdır, donanım ölçümü değildir. */
#include <math.h>
#include <stdio.h>

#include "../firmware/core/madgwick.h"
#include "../firmware/core/tilt_filter.h"
#include "plant.h"

#define PI_D 3.14159265358979
#define SCENARIO_STEPS 30000 /* 60 sn */
#define SKIP_STEPS 2500      /* ilk 5 sn ölçülmez */

typedef struct {
    const char *name;
    double roll_amp_deg;
    double roll_freq_hz;
    double roll_offset_deg;
    double pitch_deg;
    double bump_g; /* her saniye 200 ms süren darbe ivmesi */
} scenario_t;

typedef struct {
    double rms_comp;
    double rms_madg;
    double peak_comp;
    double peak_madg;
} result_t;

static result_t run(const scenario_t *sc, float tau_s, float beta)
{
    plant_params_t params = plant_default_params();
    sim_t sim;
    const ctrl_gains_t gains = {1.0f, 0.0f, 0.0f, 0.0f, 45.0f};
    tilt_filter_t comp;
    madgwick_t madg;
    result_t r = {0.0, 0.0, 0.0, 0.0};
    double sum_c = 0.0, sum_m = 0.0;
    int n = 0;

    sim_init(&sim, &params, &gains, 2024u);
    tilt_filter_init(&comp, tau_s);
    madgwick_init(&madg, beta);

    for (int i = 0; i < SCENARIO_STEPS; i++) {
        const double t = i * (double)SIM_DT_S;
        const double w = 2.0 * PI_D * sc->roll_freq_hz;
        const double roll = sc->roll_offset_deg + sc->roll_amp_deg * sin(w * t);
        const double rate = sc->roll_amp_deg * w * cos(w * t);
        const double acc = -sc->roll_amp_deg * w * w * sin(w * t);
        app_imu_t imu;

        plant_imu_sample(&sim, (float)roll, (float)rate, (float)acc, (float)sc->pitch_deg, 0.0f, &imu);
        if (fmod(t, 1.0) < 0.2) {
            imu.ay_g += (float)sc->bump_g;
        }
        tilt_filter_update(&comp, imu.ax_g, imu.ay_g, imu.az_g, imu.gx_dps, imu.gy_dps, SIM_DT_S);
        madgwick_update(&madg, imu.ax_g, imu.ay_g, imu.az_g, imu.gx_dps, imu.gy_dps, imu.gz_dps, SIM_DT_S);

        if (i >= SKIP_STEPS) {
            /* Filtrelerin açı tanımına çevrilmiş gerçek roll (gimbal: önce roll, sonra pitch). */
            const double phi = roll * PI_D / 180.0;
            const double theta = sc->pitch_deg * PI_D / 180.0;
            const double truth = atan2(sin(phi), cos(phi) * cos(theta)) * 180.0 / PI_D;
            const double ec = (double)comp.roll_deg - truth;
            const double em = (double)madg.roll_deg - truth;
            sum_c += ec * ec;
            sum_m += em * em;
            r.peak_comp = fmax(r.peak_comp, fabs(ec));
            r.peak_madg = fmax(r.peak_madg, fabs(em));
            n++;
        }
    }
    r.rms_comp = sqrt(sum_c / n);
    r.rms_madg = sqrt(sum_m / n);
    return r;
}

int main(void)
{
    const scenario_t scenarios[] = {
        {"Sabit (5 derece)", 0.0, 1.0, 5.0, 0.0, 0.0},
        {"Roll +-10, 1 Hz", 10.0, 1.0, 0.0, 0.0, 0.0},
        {"Roll +-5, 3 Hz", 5.0, 3.0, 0.0, 0.0, 0.0},
        {"Roll +-10, 1 Hz, pitch 20", 10.0, 1.0, 0.0, 20.0, 0.0},
        {"Roll +-10, 1 Hz, darbe 0.2 g", 10.0, 1.0, 0.0, 0.0, 0.2},
    };
    const float betas[] = {0.01f, 0.033f, 0.1f, 0.3f};
    const float tau_s = 0.5f;

    printf("Roll kestirim hatasi, RMS (tepe), derece. Tamamlayici tau = %.2f sn\n", (double)tau_s);
    printf("%-30s %14s", "Senaryo", "Tamamlayici");
    for (int b = 0; b < 4; b++) {
        printf("   beta=%-6.3f", (double)betas[b]);
    }
    printf("\n");
    for (size_t s = 0; s < sizeof(scenarios) / sizeof(scenarios[0]); s++) {
        const result_t base = run(&scenarios[s], tau_s, betas[0]);
        printf("%-30s %6.3f (%5.2f)", scenarios[s].name, base.rms_comp, base.peak_comp);
        for (int b = 0; b < 4; b++) {
            const result_t r = run(&scenarios[s], tau_s, betas[b]);
            printf("  %5.3f (%5.2f)", r.rms_madg, r.peak_madg);
        }
        printf("\n");
    }
    return 0;
}

/* Üç modu aynı sarsıntıda karşılaştırır; CSV ve ham telemetri dosyası yazar.
 * Çıktılar donanım ölçümü değildir, kod ve yöntem doğrulaması içindir. */
#include <math.h>
#include <stdio.h>

#include "../firmware/core/protocol.h"
#include "plant.h"

#define SETTLE_STEPS 1500 /* ilk 3 sn hata hesabına girmez */

static const ctrl_gains_t GAINS = {1.0f, 8.0f, 0.0f, 0.065f, 45.0f};
static const char *const MODE_NAMES[] = {"KAPALI", "FB", "FB+FF"};

static float run_rms(ctrl_mode_t mode, plant_params_t params, ctrl_gains_t gains, int steps)
{
    sim_t sim;
    double sum = 0.0;
    int n = 0;
    sim_init(&sim, &params, &gains, 12345u);
    for (int i = 0; i < steps; i++) {
        sim_step(&sim, mode, 0.0f, 0.0f);
        if (i >= SETTLE_STEPS) {
            const double e = sim_true_platform_roll(&sim);
            sum += e * e;
            n++;
        }
    }
    return (float)sqrt(sum / n);
}

static int16_t to_cdeg(float deg)
{
    return (int16_t)lroundf(deg * 100.0f);
}

/* KAPALI -> FB -> FB+FF evrelerini 8'er saniye koşturur. */
static int write_phase_run(const char *csv_path, const char *bin_path)
{
    FILE *csv = fopen(csv_path, "w");
    FILE *bin = fopen(bin_path, "wb");
    if (!csv || !bin) {
        fprintf(stderr, "Cikti dosyasi acilamadi\n");
        return 1;
    }
    fprintf(csv, "t_s,mode,base_deg,platform_deg,estimate_deg,cmd_deg\n");

    plant_params_t params = plant_default_params();
    sim_t sim;
    sim_init(&sim, &params, &GAINS, 12345u);
    const ctrl_mode_t phases[] = {CTRL_OFF, CTRL_FB, CTRL_FB_FF};
    uint16_t seq = 0;
    uint32_t step = 0;

    for (int ph = 0; ph < 3; ph++) {
        for (int i = 0; i < 4000; i++, step++) {
            sim_step(&sim, phases[ph], 0.0f, 0.0f);
            if (step % 5 == 0) {
                fprintf(csv, "%.3f,%s,%.3f,%.3f,%.3f,%.3f\n", (double)(step * SIM_DT_S), MODE_NAMES[ph],
                        (double)sim.base_angle_deg, (double)sim_true_platform_roll(&sim),
                        (double)sim.est_platform[CTRL_ROLL].angle_deg, (double)sim.cmd_deg[CTRL_ROLL]);
            }
            if (step % 2 == 0) { /* 250 Hz telemetri */
                proto_telemetry_t t = {0};
                uint8_t payload[PROTO_TELEMETRY_SIZE];
                uint8_t frame[PROTO_MAX_FRAME];
                t.time_ms = step * 2u;
                t.mode = (uint8_t)phases[ph];
                t.platform_roll_cdeg = to_cdeg(sim.est_platform[CTRL_ROLL].angle_deg);
                t.platform_pitch_cdeg = to_cdeg(sim.est_platform[CTRL_PITCH].angle_deg);
                t.base_roll_cdeg = to_cdeg(sim.est_base[CTRL_ROLL].angle_deg);
                t.base_pitch_cdeg = to_cdeg(sim.est_base[CTRL_PITCH].angle_deg);
                t.cmd_roll_cdeg = to_cdeg(sim.cmd_deg[CTRL_ROLL]);
                t.cmd_pitch_cdeg = to_cdeg(sim.cmd_deg[CTRL_PITCH]);
                proto_telemetry_pack(&t, payload);
                const size_t n = proto_encode(PROTO_TYPE_TELEMETRY, seq++, payload,
                                              PROTO_TELEMETRY_SIZE, frame);
                fwrite(frame, 1, n, bin);
            }
        }
    }
    fclose(csv);
    fclose(bin);
    return 0;
}

int main(void)
{
    plant_params_t params = plant_default_params();
    const float freqs[] = {0.5f, 1.0f, 2.0f};

    printf("Sarsinti +-10 derece, 60 sn benzetim. Gercek yuk RMS hatasi (derece)\n");
    printf("%-8s %8s %8s %8s\n", "Frekans", "KAPALI", "FB", "FB+FF");
    for (int f = 0; f < 3; f++) {
        params.shake_freq_hz = freqs[f];
        printf("%5.1f Hz %8.2f %8.2f %8.2f\n", (double)freqs[f],
               (double)run_rms(CTRL_OFF, params, GAINS, 30000),
               (double)run_rms(CTRL_FB, params, GAINS, 30000),
               (double)run_rms(CTRL_FB_FF, params, GAINS, 30000));
    }

    printf("\nLead (tau) duyarliligi, 1 Hz, FB+FF:\n");
    params.shake_freq_hz = 1.0f;
    const float leads[] = {0.0f, 0.03f, 0.065f, 0.10f, 0.15f};
    for (int i = 0; i < 5; i++) {
        ctrl_gains_t g = GAINS;
        g.lead_s = leads[i];
        printf("  lead %5.0f ms -> RMS %.2f\n", (double)(leads[i] * 1000.0f),
               (double)run_rms(CTRL_FB_FF, params, g, 30000));
    }
    return write_phase_run("build/sim_output.csv", "build/telemetry.bin");
}

/* STM32'nin sanal karşılığı: karttaki app katmanının aynısını sanal düzenekle çalıştırır.
 * Python'dan ctypes ile yüklenir, yer istasyonu donanım olmadan bununla konuşur. */
#include "../firmware/app/app.h"
#include "plant.h"

static sim_t sim;
static app_t app;
static app_output_t output;

void dev_init(uint32_t seed)
{
    const ctrl_gains_t gains = {1.0f, 8.0f, 0.0f, 0.065f, 45.0f};
    plant_params_t params = plant_default_params();

    sim_init(&sim, &params, &gains, seed);
    app_init(&app, &gains, 0u);
    output.roll_deg = 0.0f;
    output.pitch_deg = 0.0f;
    output.shake_deg = 0.0f;
}

void dev_rx(const uint8_t *data, int length)
{
    app_rx(&app, data, (size_t)length);
}

/* Düzeneği steps adım (2 ms) ilerletir; gönderilecek baytları out'a yazar. */
int dev_advance(int steps, uint8_t *out, int capacity)
{
    app_imu_t imu[APP_IMU_COUNT];

    for (int i = 0; i < steps; i++) {
        plant_advance(&sim, output.roll_deg, output.pitch_deg, output.shake_deg, imu);
        app_step(&app, imu, 0u, false, &output);
    }
    return (int)byte_ring_read(&app.tx, out, (size_t)capacity);
}

float dev_true_platform_roll(void)
{
    return sim_true_platform_roll(&sim);
}

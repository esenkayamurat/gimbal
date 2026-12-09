/* IMU test yazılımı: servolar, USB ve kontrol olmadan iki MPU6050'yi okur, eğimi LED'lerle gösterir.
 * Mavi buton gösterilen IMU'yu değiştirir: platform (I2C1: PB6, PB9) <-> taban (I2C3: PA8, PC9).
 *
 *   Düz dururken : seçili IMU'yu gösteren LED yavaşça yanıp söner (platform = mavi, taban = turuncu)
 *   Eğilince     : eğildiği yöndeki LED sabit yanar (10 dereceden fazla)
 *   IMU yoksa    : kırmızı LED hızlı yanıp söner
 *
 * Ölçümler imu_test_state değişkeninde tutulur; bilgisayardan SWD ile program durdurulmadan okunur. */
#include <math.h>

#include "board_hw.h"
#include "board_imu.h"
#include "stm32f4xx_hal.h"

#define STEP_MS 20u
#define DEBOUNCE_MS 60u
#define RETRY_STEPS 25u /* bağlı olmayan IMU'yu 0,5 sn'de bir yeniden dene */
#define TILT_THRESHOLD_DEG 10.0f
#define RAD_TO_DEG 57.29578f

typedef struct {
    uint32_t reads;
    uint32_t failures;
    uint8_t present;
    float ax_g, ay_g, az_g;
    float gx_dps, gy_dps, gz_dps;
    float roll_deg, pitch_deg;
} imu_test_entry_t;

/* SWD ile okunur: [0] platform, [1] taban. */
volatile imu_test_entry_t imu_test_state[APP_IMU_COUNT];

/* Ana yazılımın döngü zamanlayıcısı burada kullanılmaz; kesme dosyası adını bekler. */
void board_loop_timer_isr(void)
{
}

static void record(int index, const app_imu_t *imu)
{
    volatile imu_test_entry_t *e = &imu_test_state[index];

    e->reads++;
    e->present = imu->valid ? 1u : 0u;
    if (!imu->valid) {
        e->failures++;
        return;
    }
    e->ax_g = imu->ax_g;
    e->ay_g = imu->ay_g;
    e->az_g = imu->az_g;
    e->gx_dps = imu->gx_dps;
    e->gy_dps = imu->gy_dps;
    e->gz_dps = imu->gz_dps;
    /* Yalnızca ivmeölçerden eğim: test için yeterli, filtre gerekmez. */
    e->roll_deg = atan2f(imu->ay_g, imu->az_g) * RAD_TO_DEG;
    e->pitch_deg = atan2f(-imu->ax_g, sqrtf(imu->ay_g * imu->ay_g + imu->az_g * imu->az_g)) * RAD_TO_DEG;
}

/* Kart üzerindeki LED'ler daire biçimindedir: yeşil sol, turuncu üst, kırmızı sağ, mavi alt. */
static uint8_t tilt_leds(const volatile imu_test_entry_t *e)
{
    uint8_t leds = 0u;

    if (e->roll_deg > TILT_THRESHOLD_DEG) {
        leds |= APP_LED_RED;
    } else if (e->roll_deg < -TILT_THRESHOLD_DEG) {
        leds |= APP_LED_GREEN;
    }
    if (e->pitch_deg > TILT_THRESHOLD_DEG) {
        leds |= APP_LED_ORANGE;
    } else if (e->pitch_deg < -TILT_THRESHOLD_DEG) {
        leds |= APP_LED_BLUE;
    }
    return leds;
}

static uint8_t show(int selected, uint32_t now)
{
    const volatile imu_test_entry_t *e = &imu_test_state[selected];

    if (!e->present) {
        return ((now / 100u) % 2u) ? APP_LED_RED : 0u;
    }
    const uint8_t tilt = tilt_leds(e);
    if (tilt != 0u) {
        return tilt;
    }
    if ((now / 500u) % 2u) {
        return selected == APP_IMU_PLATFORM ? APP_LED_BLUE : APP_LED_ORANGE;
    }
    return 0u;
}

int main(void)
{
    int selected = APP_IMU_PLATFORM;
    uint32_t step = 0;
    uint32_t pressed_since = 0;
    bool handled = false;

    HAL_Init();
    board_clock_init();
    board_gpio_init();
    board_imu_init();

    for (;;) {
        const uint32_t now = HAL_GetTick();
        app_imu_t imu;

        for (int i = 0; i < APP_IMU_COUNT; i++) {
            board_imu_read(i, step, RETRY_STEPS, &imu);
            record(i, &imu);
        }

        /* Basılı tutmak tek geçiş sayılır. */
        if (board_button_pressed()) {
            if (pressed_since == 0u) {
                pressed_since = now;
            } else if (!handled && now - pressed_since >= DEBOUNCE_MS) {
                handled = true;
                selected = selected == APP_IMU_PLATFORM ? APP_IMU_BASE : APP_IMU_PLATFORM;
            }
        } else {
            pressed_since = 0u;
            handled = false;
        }

        board_show_leds(show(selected, now));
        step++;
        HAL_Delay(STEP_MS);
    }
}

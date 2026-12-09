/* Servo test yazılımı: IMU, USB ve kontrol döngüsü olmadan yalnızca PE9 servosunu sürer.
 * Kart açılınca 2 sn ortada bekler, sonra PE9 servosu sabit hızla sürekli döner; butona gerek yoktur.
 * PE11 ve PE13 hep ortadadır. Mavi buton adımlar arasında geçirir; her adım LED'le gösterilir.
 *
 *   Yeşil      : sabit hızla ±45° gidip gelme, dişliler hiç durmaz - açılış adımı
 *   Turuncu    : yavaşça ±30° gidip gelme (uçlarda yavaşlar)
 *   Mavi       : ortada sabit (1500 µs) - kolları bu konumda takın
 *   Tüm LED'ler: servo ayarı - 3 sn arayla -45°, 0°, +45°
 *
 * Her hareket ortadan başlar; servo sıçramaz. */
#include <math.h>

#include "board_hw.h"
#include "stm32f4xx_hal.h"

#define STEP_MS 20u /* servo periyodu */
#define DEBOUNCE_MS 60u
#define STARTUP_CENTER_MS 2000u
#define RUN_AMPLITUDE_DEG 45.0f
#define RUN_SPEED_DPS 90.0f /* uçtan uca 1 sn */
#define SWEEP_PERIOD_S 4.0f
#define HOLD_MS 3000u
#define TWO_PI_F 6.28318531f

/* Sürülecek kanal: 0 = PE9 (roll), 1 = PE11 (pitch), 2 = PE13 (sarsıntı); build_stm32.py --servo ile seçilir. */
#ifndef SERVO_TEST_CHANNEL
#define SERVO_TEST_CHANNEL 0
#endif

enum { STAGE_RUN, STAGE_SWEEP, STAGE_CENTER, STAGE_CALIBRATE, STAGE_COUNT };

static const uint8_t stage_leds[STAGE_COUNT] = {
    APP_LED_GREEN, APP_LED_ORANGE, APP_LED_BLUE, APP_LED_GREEN | APP_LED_ORANGE | APP_LED_RED | APP_LED_BLUE,
};

/* Ana yazılımın döngü zamanlayıcısı burada kullanılmaz; kesme dosyası adını bekler. */
void board_loop_timer_isr(void)
{
}

/* Üçgen dalga: 0'dan başlar, sabit hızla +A'ya, -A'ya ve geri gider. */
static float triangle(uint32_t elapsed_ms, float amplitude_deg, float speed_dps)
{
    const float period_s = 4.0f * amplitude_deg / speed_dps;
    float phase = fmodf((float)elapsed_ms / 1000.0f, period_s) / period_s; /* 0..1 */

    if (phase < 0.25f) {
        return amplitude_deg * 4.0f * phase;
    }
    if (phase < 0.75f) {
        return amplitude_deg * (2.0f - 4.0f * phase);
    }
    return amplitude_deg * (4.0f * phase - 4.0f);
}

static float pe9_angle(int stage, uint32_t elapsed_ms)
{
    static const float calibration_deg[] = {0.0f, -45.0f, 0.0f, 45.0f};

    switch (stage) {
    case STAGE_RUN:
        return triangle(elapsed_ms, RUN_AMPLITUDE_DEG, RUN_SPEED_DPS);
    case STAGE_SWEEP:
        return 30.0f * sinf(TWO_PI_F * (float)elapsed_ms / (SWEEP_PERIOD_S * 1000.0f));
    case STAGE_CALIBRATE:
        return calibration_deg[(elapsed_ms / HOLD_MS) % 4u];
    default:
        return 0.0f;
    }
}

int main(void)
{
    int stage = STAGE_RUN;
    uint32_t stage_start;
    uint32_t pressed_since = 0;
    bool handled = false;

    HAL_Init();
    board_clock_init();
    board_gpio_init();
    board_pwm_init();
    board_show_leds(APP_LED_BLUE);
    HAL_Delay(STARTUP_CENTER_MS); /* servo ortaya otursun */
    stage_start = HAL_GetTick();

    for (;;) {
        const uint32_t now = HAL_GetTick();
        const float angle = pe9_angle(stage, now - stage_start);
        const app_output_t out = {SERVO_TEST_CHANNEL == 0 ? angle : 0.0f, SERVO_TEST_CHANNEL == 1 ? angle : 0.0f,
                                  SERVO_TEST_CHANNEL == 2 ? angle : 0.0f};

        /* Basılı tutmak tek geçiş sayılır. */
        if (board_button_pressed()) {
            if (pressed_since == 0u) {
                pressed_since = now;
            } else if (!handled && now - pressed_since >= DEBOUNCE_MS) {
                handled = true;
                stage = (stage + 1) % STAGE_COUNT;
                stage_start = now;
            }
        } else {
            pressed_since = 0u;
            handled = false;
        }

        board_set_servos(&out);
        board_show_leds(stage_leds[stage]);
        HAL_Delay(STEP_MS);
    }
}

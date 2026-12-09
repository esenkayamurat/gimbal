/* STM32F407G-DISC1 ana program: donanımı hazırlar, 500 Hz döngüde app katmanını çalıştırır.
 *
 * Pinler (ST'nin kart dosyalarına göre kart üzerindeki parçalarla çakışmaz; PB6/PB9 hariç):
 *   I2C1 PB6 SCL, PB9 SDA  -> platform IMU (hattı ses yongası da kullanır, PD4 ile sıfırda tutulur)
 *   I2C3 PA8 SCL, PC9 SDA  -> taban IMU
 *   TIM1 PE9, PE11, PE13   -> roll, pitch, sarsıntı servosu
 *   USART2 PA2 TX, PA3 RX  -> Raspberry Pi seri portu (telemetri ve komutlar)
 *   PA0 buton, PD12-15 LED, PE5 döngü ölçüm pini, PA9-12 USB */
#include <stdbool.h>

#include "../app/app.h"
#include "board_config.h"
#include "board_hw.h"
#include "board_imu.h"
#include "board_uart.h"
#include "stm32f4xx_hal.h"
#include "usb/board_usb.h"

#define LOOP_PERIOD_US 2000u /* 500 Hz */
#define IMU_RETRY_STEPS 250u /* arızalı IMU'yu 500 ms'de bir yeniden dene */
#define BUTTON_DEBOUNCE_STEPS 25u
#define WATCHDOG_RELOAD_MS 200u

static TIM_HandleTypeDef loop_timer;
static IWDG_HandleTypeDef watchdog;
static app_t app;
static byte_ring_t usb_tx; /* app.tx'in USB'ye giden kopyası */

volatile uint32_t board_tick_count;

void board_loop_timer_isr(void)
{
    __HAL_TIM_CLEAR_FLAG(&loop_timer, TIM_FLAG_UPDATE);
    /* Yavaş çevre birimi yoluna yazma geç ulaşır; geri okumazsak kesme aynı periyotta
     * ikinci kez tetiklenir ve her adım aşım sayılır. */
    (void)loop_timer.Instance->SR;
    board_tick_count++;
}

/* TIM6 84 MHz'de: 1 µs çözünürlük, 500 Hz kesme. */
static void loop_timer_init(void)
{
    __HAL_RCC_TIM6_CLK_ENABLE();
    loop_timer.Instance = TIM6;
    loop_timer.Init.Prescaler = 84u - 1u;
    loop_timer.Init.CounterMode = TIM_COUNTERMODE_UP;
    loop_timer.Init.Period = LOOP_PERIOD_US - 1u;
    loop_timer.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_Base_Init(&loop_timer) != HAL_OK) {
        board_fatal_error();
    }
    HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
    HAL_TIM_Base_Start_IT(&loop_timer);
}

static void watchdog_init(void)
{
    /* LSI ~32 kHz / 32 = ~1 kHz. LSI toleransı geniş olduğundan süre yaklaşıktır. */
    watchdog.Instance = IWDG;
    watchdog.Init.Prescaler = IWDG_PRESCALER_32;
    watchdog.Init.Reload = WATCHDOG_RELOAD_MS;
    if (HAL_IWDG_Init(&watchdog) != HAL_OK) {
        board_fatal_error();
    }
}

static uint32_t read_cycle_counter(void)
{
    return DWT->CYCCNT;
}

static void cycle_counter_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static void poll_button(void)
{
    static uint32_t held_steps;
    const bool pressed = board_button_pressed();

    if (!pressed) {
        held_steps = 0;
    } else if (++held_steps == BUTTON_DEBOUNCE_STEPS) {
        app_button(&app);
    }
}

/* Komutlar iki yoldan da gelebilir: USB (CN5) ve USART2 (Pi). */
static void pump_rx(void)
{
    uint8_t buffer[64];
    size_t count;

    while ((count = board_usb_read(buffer, sizeof(buffer))) > 0u) {
        app_rx(&app, buffer, count);
    }
    while ((count = board_uart_read(buffer, sizeof(buffer))) > 0u) {
        app_rx(&app, buffer, count);
    }
}

/* Telemetri iki yola da gider; bağlı olmayan USB yolu kuyruk doldurmaz. */
static void pump_tx(void)
{
    uint8_t chunk[256];
    size_t count;

    while ((count = byte_ring_read(&app.tx, chunk, sizeof(chunk))) > 0u) {
        board_uart_write(chunk, count);
        if (board_usb_connected()) {
            byte_ring_write(&usb_tx, chunk, count);
        }
    }
    board_usb_service(&usb_tx);
}

int main(void)
{
    const ctrl_gains_t gains = BOARD_DEFAULT_GAINS;
    const uint8_t boot_flags = __HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) ? PROTO_FLAG_WATCHDOG_RESET : 0u;
    uint32_t last_tick;
    uint16_t loop_us = 0;

    __HAL_RCC_CLEAR_RESET_FLAGS();
    HAL_Init();
    board_clock_init();
    board_gpio_init();
    board_pwm_init();
    cycle_counter_init();
    board_imu_init();
    app_init(&app, &gains, boot_flags);
    app_set_cycle_counter(&app, read_cycle_counter);
    board_usb_init();
    byte_ring_init(&usb_tx);
    board_uart_init(BOARD_UART_BAUD);
    watchdog_init();
    loop_timer_init();
    last_tick = board_tick_count;

    for (;;) {
        /* Her adım kesmeyi bekler; adım süreden uzun sürerse overrun işaretlenir. */
        while (board_tick_count == last_tick) {
        }
        const uint32_t now = board_tick_count;
        const bool overrun = (now - last_tick) > 1u;
        last_tick = now;

        const uint32_t start_cycles = DWT->CYCCNT;
        app_imu_t imu[APP_IMU_COUNT];
        app_output_t output;

        HAL_GPIO_WritePin(GPIOE, GPIO_PIN_5, GPIO_PIN_SET);
        board_imu_read(APP_IMU_PLATFORM, app.step, IMU_RETRY_STEPS, &imu[APP_IMU_PLATFORM]);
        board_imu_read(APP_IMU_BASE, app.step, IMU_RETRY_STEPS, &imu[APP_IMU_BASE]);
        pump_rx();
        poll_button();
        app_step(&app, imu, loop_us, overrun, &output);
        board_set_servos(&output);
        board_show_leds(app_leds(&app));
        pump_tx();
        HAL_IWDG_Refresh(&watchdog);
        HAL_GPIO_WritePin(GPIOE, GPIO_PIN_5, GPIO_PIN_RESET);

        loop_us = (uint16_t)((DWT->CYCCNT - start_cycles) / (SystemCoreClock / 1000000u));
    }
}

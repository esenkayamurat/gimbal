#include "board_hw.h"

#include "board_config.h"
#include "stm32f4xx_hal.h"

#define PWM_PERIOD_US 20000u /* 50 Hz */
#define PULSE_MIN_US 1000u
#define PULSE_MAX_US 2000u

static const board_servo_t servo_roll = BOARD_SERVO_ROLL;
static const board_servo_t servo_pitch = BOARD_SERVO_PITCH;
static const board_servo_t servo_shake = BOARD_SERVO_SHAKE;
static const uint32_t pwm_channels[3] = {TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3};

static TIM_HandleTypeDef pwm_timer;

void board_fatal_error(void)
{
    __disable_irq();
    for (;;) {
    }
}

void board_clock_init(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState = RCC_HSE_ON;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM = 8;
    osc.PLL.PLLN = 336;
    osc.PLL.PLLP = RCC_PLLP_DIV2;
    osc.PLL.PLLQ = 7;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
        board_fatal_error();
    }

    clk.ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV4;
    clk.APB2CLKDivider = RCC_HCLK_DIV2;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_5) != HAL_OK) {
        board_fatal_error();
    }
}

void board_gpio_init(void)
{
    GPIO_InitTypeDef init = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();

    init.Mode = GPIO_MODE_OUTPUT_PP;
    init.Pull = GPIO_NOPULL;
    init.Speed = GPIO_SPEED_FREQ_LOW;
    init.Pin = GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15 | GPIO_PIN_4;
    HAL_GPIO_WritePin(GPIOD, init.Pin, GPIO_PIN_RESET); /* PD4 düşük: ses yongası sıfırda */
    HAL_GPIO_Init(GPIOD, &init);

    init.Pin = GPIO_PIN_5;
    init.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOE, &init);

    init.Pin = GPIO_PIN_0;
    init.Mode = GPIO_MODE_INPUT;
    init.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &init);
}

static uint32_t servo_pulse_us(const board_servo_t *servo, float angle_deg)
{
    return (uint32_t)servo_angle_to_us(angle_deg * servo->direction, servo->center_us, servo->us_per_deg);
}

/* TIM1 168 MHz'de: 1 µs çözünürlük, 50 Hz. Darbeler baştan ortada olduğundan servolar sıçramaz. */
void board_pwm_init(void)
{
    TIM_OC_InitTypeDef channel = {0};
    GPIO_InitTypeDef pins = {0};
    const uint32_t center[3] = {servo_pulse_us(&servo_roll, 0.0f), servo_pulse_us(&servo_pitch, 0.0f),
                                servo_pulse_us(&servo_shake, 0.0f)};

    __HAL_RCC_TIM1_CLK_ENABLE();
    pwm_timer.Instance = TIM1;
    pwm_timer.Init.Prescaler = 168u - 1u;
    pwm_timer.Init.CounterMode = TIM_COUNTERMODE_UP;
    pwm_timer.Init.Period = PWM_PERIOD_US - 1u;
    pwm_timer.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    pwm_timer.Init.RepetitionCounter = 0;
    pwm_timer.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_PWM_Init(&pwm_timer) != HAL_OK) {
        board_fatal_error();
    }

    channel.OCMode = TIM_OCMODE_PWM1;
    channel.OCPolarity = TIM_OCPOLARITY_HIGH;
    channel.OCFastMode = TIM_OCFAST_DISABLE;
    channel.OCIdleState = TIM_OCIDLESTATE_RESET;
    for (int i = 0; i < 3; i++) {
        channel.Pulse = center[i];
        if (HAL_TIM_PWM_ConfigChannel(&pwm_timer, &channel, pwm_channels[i]) != HAL_OK) {
            board_fatal_error();
        }
    }

    pins.Pin = GPIO_PIN_9 | GPIO_PIN_11 | GPIO_PIN_13;
    pins.Mode = GPIO_MODE_AF_PP;
    pins.Pull = GPIO_NOPULL;
    pins.Speed = GPIO_SPEED_FREQ_LOW;
    pins.Alternate = GPIO_AF1_TIM1;
    HAL_GPIO_Init(GPIOE, &pins);

    for (int i = 0; i < 3; i++) {
        HAL_TIM_PWM_Start(&pwm_timer, pwm_channels[i]);
    }
}

void board_set_servo_pulse_us(int channel, uint32_t pulse_us)
{
    if (channel < 0 || channel > 2) {
        return;
    }
    if (pulse_us < PULSE_MIN_US) {
        pulse_us = PULSE_MIN_US;
    } else if (pulse_us > PULSE_MAX_US) {
        pulse_us = PULSE_MAX_US;
    }
    /* Ön yükleme açık: yeni değer bir sonraki 20 ms periyodunun başında geçerli olur. */
    __HAL_TIM_SET_COMPARE(&pwm_timer, pwm_channels[channel], pulse_us);
}

void board_set_servos(const app_output_t *out)
{
    board_set_servo_pulse_us(0, servo_pulse_us(&servo_roll, out->roll_deg));
    board_set_servo_pulse_us(1, servo_pulse_us(&servo_pitch, out->pitch_deg));
    board_set_servo_pulse_us(2, servo_pulse_us(&servo_shake, out->shake_deg));
}

void board_show_leds(uint8_t leds)
{
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12, (leds & APP_LED_GREEN) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13, (leds & APP_LED_ORANGE) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, (leds & APP_LED_RED) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_15, (leds & APP_LED_BLUE) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

bool board_button_pressed(void)
{
    return HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_SET;
}

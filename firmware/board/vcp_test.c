/* ST-LINK sanal seri portu (bilgisayarda COMx) hangi UART'a bağlı? Her aday UART kendi adını
 * 115200 baud ile yarım saniyede bir gönderir; bilgisayarda gelen mesaj bağlı olanı gösterir.
 * Kart üzerinde başka işi olan pinler (IMU hattı PB6, buton PA0, USB algılama PA9) kullanılmaz.
 *
 *   USART2 TX PA2, USART3 TX PD8 ve PB10, UART4 TX PC10, UART5 TX PC12, USART6 TX PC6
 *   Yeşil LED her mesajda yanıp söner. */
#include <stdio.h>
#include <string.h>

#include "board_hw.h"
#include "stm32f4xx_hal.h"

#define BAUD 115200u
#define MESSAGE_MS 500u

typedef struct {
    USART_TypeDef *instance;
    const char *name;
    UART_HandleTypeDef handle;
} candidate_t;

static candidate_t candidates[] = {
    {USART2, "USART2 (PA2)", {0}},
    {USART3, "USART3 (PD8/PB10)", {0}},
    {UART4, "UART4 (PC10)", {0}},
    {UART5, "UART5 (PC12)", {0}},
    {USART6, "USART6 (PC6)", {0}},
};

/* Ana yazılımın döngü zamanlayıcısı burada kullanılmaz; kesme dosyası adını bekler. */
void board_loop_timer_isr(void)
{
}

static void tx_pin(GPIO_TypeDef *port, uint16_t pin, uint8_t alternate)
{
    GPIO_InitTypeDef init = {0};

    init.Pin = pin;
    init.Mode = GPIO_MODE_AF_PP;
    init.Pull = GPIO_PULLUP;
    init.Speed = GPIO_SPEED_FREQ_HIGH;
    init.Alternate = alternate;
    HAL_GPIO_Init(port, &init);
}

static void uart_init(void)
{
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_USART3_CLK_ENABLE();
    __HAL_RCC_UART4_CLK_ENABLE();
    __HAL_RCC_UART5_CLK_ENABLE();
    __HAL_RCC_USART6_CLK_ENABLE();

    tx_pin(GPIOA, GPIO_PIN_2, GPIO_AF7_USART2);
    tx_pin(GPIOD, GPIO_PIN_8, GPIO_AF7_USART3);
    tx_pin(GPIOB, GPIO_PIN_10, GPIO_AF7_USART3);
    tx_pin(GPIOC, GPIO_PIN_10, GPIO_AF8_UART4);
    tx_pin(GPIOC, GPIO_PIN_12, GPIO_AF8_UART5);
    tx_pin(GPIOC, GPIO_PIN_6, GPIO_AF8_USART6);

    for (size_t i = 0; i < sizeof(candidates) / sizeof(candidates[0]); i++) {
        UART_HandleTypeDef *u = &candidates[i].handle;
        u->Instance = candidates[i].instance;
        u->Init.BaudRate = BAUD;
        u->Init.WordLength = UART_WORDLENGTH_8B;
        u->Init.StopBits = UART_STOPBITS_1;
        u->Init.Parity = UART_PARITY_NONE;
        u->Init.Mode = UART_MODE_TX;
        u->Init.HwFlowCtl = UART_HWCONTROL_NONE;
        u->Init.OverSampling = UART_OVERSAMPLING_16;
        if (HAL_UART_Init(u) != HAL_OK) {
            board_fatal_error();
        }
    }
}

int main(void)
{
    uint32_t count = 0;

    HAL_Init();
    board_clock_init();
    board_gpio_init();
    uart_init();

    for (;;) {
        for (size_t i = 0; i < sizeof(candidates) / sizeof(candidates[0]); i++) {
            char text[48];
            const int length = snprintf(text, sizeof(text), "%s %lu\r\n", candidates[i].name, (unsigned long)count);
            HAL_UART_Transmit(&candidates[i].handle, (uint8_t *)text, (uint16_t)length, 50);
        }
        count++;
        board_show_leds(APP_LED_GREEN);
        HAL_Delay(100);
        board_show_leds(0u);
        HAL_Delay(MESSAGE_MS - 100u);
    }
}

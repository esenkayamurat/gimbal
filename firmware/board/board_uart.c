#include "board_uart.h"

#include "../core/byte_ring.h"
#include "stm32f4xx_hal.h"

static byte_ring_t rx_ring;
static byte_ring_t tx_ring;

void board_uart_init(uint32_t baud)
{
    GPIO_InitTypeDef pins = {0};

    byte_ring_init(&rx_ring);
    byte_ring_init(&tx_ring);
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART2_CLK_ENABLE();

    pins.Pin = GPIO_PIN_2 | GPIO_PIN_3;
    pins.Mode = GPIO_MODE_AF_PP;
    pins.Pull = GPIO_PULLUP; /* bağlı değilken RX boşta yüksek kalsın, sahte bayt gelmesin */
    pins.Speed = GPIO_SPEED_FREQ_HIGH;
    pins.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &pins);

    /* 16 kat örneklemede BRR = PCLK1 / baud (yuvarlanmış). */
    USART2->CR1 = 0;
    USART2->BRR = (HAL_RCC_GetPCLK1Freq() + baud / 2u) / baud;
    USART2->CR2 = 0;
    USART2->CR3 = 0;
    USART2->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;

    HAL_NVIC_SetPriority(USART2_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
}

size_t board_uart_read(uint8_t *out, size_t capacity)
{
    return byte_ring_read(&rx_ring, out, capacity);
}

size_t board_uart_write(const uint8_t *data, size_t length)
{
    const size_t written = byte_ring_write(&tx_ring, data, length);
    if (written > 0u) {
        USART2->CR1 |= USART_CR1_TXEIE; /* kesme kuyruğu boşaltır, boşalınca kendini kapatır */
    }
    return written;
}

void board_uart_isr(void)
{
    const uint32_t status = USART2->SR;

    /* Gelen bayt ya da taşma: DR okumak ikisini de temizler. */
    if (status & (USART_SR_RXNE | USART_SR_ORE)) {
        const uint8_t byte = (uint8_t)USART2->DR;
        if (status & USART_SR_RXNE) {
            byte_ring_write(&rx_ring, &byte, 1u);
        }
    }
    if ((USART2->CR1 & USART_CR1_TXEIE) && (status & USART_SR_TXE)) {
        uint8_t byte;
        if (byte_ring_read(&tx_ring, &byte, 1u) == 1u) {
            USART2->DR = byte;
        } else {
            USART2->CR1 &= ~USART_CR1_TXEIE;
        }
    }
}

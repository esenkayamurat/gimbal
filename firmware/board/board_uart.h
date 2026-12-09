/* USART2 seri bağlantı (PA2 TX, PA3 RX): Raspberry Pi'nin GPIO seri portuna gider.
 * Gönderim ve alım kesmeyle yapılır; ana döngü hiçbir zaman beklemez. */
#ifndef BOARD_UART_H
#define BOARD_UART_H

#include <stddef.h>
#include <stdint.h>

#define BOARD_UART_BAUD 230400u

void board_uart_init(uint32_t baud);

/* Gelen baytları okur; yoksa 0 döndürür. */
size_t board_uart_read(uint8_t *out, size_t capacity);

/* Baytları gönderim kuyruğuna koyar. Yer yoksa hiçbirini koymaz ve 0 döndürür
 * (çerçeve yarım gitmez; yer istasyonu sıra numarasından kaybı görür). */
size_t board_uart_write(const uint8_t *data, size_t length);

/* USART2 kesmesinden çağrılır. */
void board_uart_isr(void);

#endif

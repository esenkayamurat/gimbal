/* USB CDC sanal seri port: kesmeyle ana döngü arasında kuyruklarla veri alışverişi. */
#ifndef BOARD_USB_H
#define BOARD_USB_H

#include <stdbool.h>

#include "../../core/byte_ring.h"

void board_usb_init(void);

/* Bilgisayar kartı tanıyıp yapılandırdıysa true. */
bool board_usb_connected(void);

/* Gelen baytları okur; yoksa 0 döndürür. */
size_t board_usb_read(uint8_t *out, size_t capacity);

/* Port boşsa tx kuyruğundan bir paket gönderir; hiçbir zaman beklemez. */
void board_usb_service(byte_ring_t *tx);

#endif

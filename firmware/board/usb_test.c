/* USB test yazılımı: IMU, servo ve kontrol olmadan yalnızca USB sanal seri portunu (CN5) dener.
 * Yarım saniyede bir "merhaba N" gönderir, gelen baytları geri yollar.
 *
 *   Mavi sabit        : bilgisayar kartı tanıdı (USB yapılandırıldı)
 *   Kırmızı yanıp söner: henüz tanınmadı
 *   Yeşil             : her mesajda yanıp söner */
#include <stdio.h>

#include "board_hw.h"
#include "stm32f4xx_hal.h"
#include "usb/board_usb.h"

#define MESSAGE_MS 500u

static byte_ring_t tx;

/* Ana yazılımın döngü zamanlayıcısı burada kullanılmaz; kesme dosyası adını bekler. */
void board_loop_timer_isr(void)
{
}

int main(void)
{
    uint32_t count = 0;
    uint32_t last_message = 0;
    uint8_t echo[64];

    HAL_Init();
    board_clock_init();
    board_gpio_init();
    byte_ring_init(&tx);
    board_usb_init();

    for (;;) {
        const uint32_t now = HAL_GetTick();
        const bool connected = board_usb_connected();
        uint8_t leds = connected ? APP_LED_BLUE : (((now / 250u) % 2u) ? APP_LED_RED : 0u);

        if (now - last_message >= MESSAGE_MS) {
            char text[32];
            const int length = snprintf(text, sizeof(text), "merhaba %lu\r\n", (unsigned long)count++);
            last_message = now;
            if (connected) {
                byte_ring_write(&tx, (const uint8_t *)text, (size_t)length);
            }
        }
        const size_t received = board_usb_read(echo, sizeof(echo));
        if (received > 0u) {
            byte_ring_write(&tx, echo, received);
        }
        if (now - last_message < 100u) {
            leds |= APP_LED_GREEN;
        }
        board_usb_service(&tx);
        board_show_leds(leds);
    }
}

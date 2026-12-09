/* Ana yazılım ve servo test yazılımının ortak donanım kurulumu: saat, GPIO, servo PWM, LED, buton. */
#ifndef BOARD_HW_H
#define BOARD_HW_H

#include <stdbool.h>
#include <stdint.h>

#include "../app/app.h"

/* Kesmeleri kapatıp kilitlenir; ana yazılımda watchdog kartı yeniden başlatır. */
void board_fatal_error(void);

/* 8 MHz HSE -> 168 MHz sistem, 48 MHz USB. */
void board_clock_init(void);

/* LED'ler (PD12-15), ses yongası sıfırı (PD4), ölçüm pini (PE5), buton (PA0). */
void board_gpio_init(void);

/* TIM1 50 Hz PWM (PE9 roll, PE11 pitch, PE13 sarsıntı); servolar ortada başlar. */
void board_pwm_init(void);

/* Açıları board_config.h'deki ayarlarla darbeye çevirir (1000–2000 µs ile sınırlı). */
void board_set_servos(const app_output_t *out);

/* Ham darbe genişliği (µs); 1000–2000 µs ile sınırlanır. Kanal: 0 roll, 1 pitch, 2 sarsıntı. */
void board_set_servo_pulse_us(int channel, uint32_t pulse_us);

void board_show_leds(uint8_t leds);

bool board_button_pressed(void);

#endif

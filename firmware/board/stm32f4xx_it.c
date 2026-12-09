/* Kesme işleyicileri. Hata kesmeleri kartı kilitler; watchdog yeniden başlatır. */
#include "stm32f4xx_hal.h"

extern PCD_HandleTypeDef hpcd;
void board_loop_timer_isr(void);
void board_uart_isr(void);

/* C kütüphanesinin beklediği dosya işlevleri: kullanılmıyor, hepsi hata döndürür. */
int _close(int fd)
{
    (void)fd;
    return -1;
}

int _lseek(int fd, int offset, int whence)
{
    (void)fd;
    (void)offset;
    (void)whence;
    return -1;
}

int _read(int fd, char *buffer, int length)
{
    (void)fd;
    (void)buffer;
    (void)length;
    return -1;
}

int _write(int fd, const char *buffer, int length)
{
    (void)fd;
    (void)buffer;
    return length;
}

void SysTick_Handler(void)
{
    HAL_IncTick();
}

void TIM6_DAC_IRQHandler(void)
{
    board_loop_timer_isr();
}

void USART2_IRQHandler(void)
{
    board_uart_isr();
}

void OTG_FS_IRQHandler(void)
{
    HAL_PCD_IRQHandler(&hpcd);
}

void NMI_Handler(void)
{
}

static void hang(void)
{
    __disable_irq();
    for (;;) {
    }
}

void HardFault_Handler(void)
{
    hang();
}

void MemManage_Handler(void)
{
    hang();
}

void BusFault_Handler(void)
{
    hang();
}

void UsageFault_Handler(void)
{
    hang();
}


//*************************************************************************************************
//
// Основной модуль инициализации
//
//*************************************************************************************************

#include <stdint.h>
#include <stdbool.h>

#include "stm32f10x.h"
#include "cmsis_os2.h"
#include "gpio_stm32f10x.h"

#include "led.h"
#include "uart.h"
#include "config.h"
#include "ws2812.h"
#include "command.h"
#include "control.h"
#include "audio.h"
#include "ir_nec.h"
#include "beep.h"
#include "demo.h"
#include "check.h"
#include "fft.h"

#ifdef HARDWARE_TEST
#include "test.h"
#endif

//*************************************************************************************************
// Прототипы локальных функций
//*************************************************************************************************
#if defined( FW_RELEASE )
static void WdtInit( void );
#endif

//*************************************************************************************************
// Переменные с внешним доступом
//*************************************************************************************************
uint32_t reset_flg;

//*************************************************************************************************
// Основная функция
//*************************************************************************************************
int main( void ) {

    //сохраним источник сброса
    reset_flg = ( RCC->CSR >>= 26 );
    RCC_ClearFlag();

    //установка частоты шины APB1 = 36,000,000 Hz
    //APB1: DAC, PWR, BKP, CAN, USB, I2C, UART2,3,4,5, SPI2,3, IWGD, WWDG
    //APB1: TIM2-7 timer clock = APB1 * 2 = 72,000,000 Hz
    RCC_PCLK1Config( RCC_HCLK_Div2 );

    //установка частоты шины APB2 = 72,000,000
    //APB2: EXTI, GPIO, TIM1/8, SPI1, ADC, USART1
    RCC_PCLK2Config( RCC_HCLK_Div1 );

    //Установка группы приоритетов
    NVIC_SetPriorityGrouping( 7 );

    CheckInit();
    ConfigInit();
    LedInit();
    UartInit();
    FFTInit();
    AudioInit();
    IRNecInit();
    BeepInit();
    ColorInit();
    ControlInit();
    WS2812Init();
    CommandInit();

    //Т.к. при вызове USART_Initialize() вызывается GPIO_AFConfigure() с изменением
    //AFIO->MAPR установку режима JTAG/SWD необходимо выполнить после инициализации UART
    //JTAG-DP Disabled and SW-DP Enabled (PA15, PB3, PB4) -> free
    GPIO_AFConfigure( AFIO_SWJ_JTAG_NO_SW );

    #if defined( FW_RELEASE )
    WdtInit();
    #endif

    osKernelInitialize();
    osKernelStart();

    while( 1 );

 }

//*************************************************************************************************
// Инициализация таймера WDT
//-------------------------------------------------------------------------------------------------
// Интервал перезапуска: 1/40000 * 64 * 2000 = 3.2 sec
//*************************************************************************************************
#if defined( FW_RELEASE )
static void WdtInit( void ) {

    IWDG_WriteAccessCmd( IWDG_WriteAccess_Enable );
    IWDG_SetPrescaler( IWDG_Prescaler_64 );
    IWDG_WriteAccessCmd( IWDG_WriteAccess_Enable );
    IWDG_SetReload( 2000 );
    IWDG_WriteAccessCmd( IWDG_WriteAccess_Enable );
    IWDG_Enable();
 }
#endif

//*************************************************************************************************
// Функция перезапуска WDT таймера
//*************************************************************************************************
void WdtReload( void ) {

    IWDG_WriteAccessCmd( IWDG_WriteAccess_Enable );
    IWDG_ReloadCounter();
    IWDG_WriteAccessCmd( IWDG_WriteAccess_Disable );
 }

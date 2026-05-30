
//*************************************************************************************************
//
// Модуль управления демонстрационным режимом
//
//*************************************************************************************************

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "cmsis_os2.h"
#include "stm32f10x.h"

#include "main.h"
#include "ports.h"
#include "parse.h"
#include "ws2812.h"
#include "events.h"

//*************************************************************************************************
// Внешние переменные
//*************************************************************************************************

//*************************************************************************************************
// Переменные с внешним доступом
//*************************************************************************************************

//*************************************************************************************************
// Локальные константы
//*************************************************************************************************
#define INCDEC              4               //значение изменения яркости
#define BRIGHTNESS          255               //яркость свечения светодиодов

//*************************************************************************************************
// Локальные переменные
//*************************************************************************************************
static uint8_t demo = 0;
static bool inc = true;
static uint8_t ligth = 0;

#pragma pack( push, 1 )
static LRGB demo_color[CFG_LINE_COUNT * CFG_LED_PER_LINE];
static LRGB demo_backup[CFG_LED_PER_LINE];
#pragma pack( pop )

static osTimerId_t timer1 = NULL, timer2 = NULL;

//*************************************************************************************************
// Атрибуты объектов RTOS
//*************************************************************************************************
static const osThreadAttr_t task1_attr = {
    .name = "Demo", 
    .stack_size = 128,
    .priority = osPriorityNormal
 };

//*************************************************************************************************
// Прототипы локальных функций
//*************************************************************************************************
static void TaskDemo( void *argument );
static void Timer1CallBack( void *arg );
static void Timer2CallBack( void *arg );

static void Demo1( uint8_t mode );
static void Demo2( uint8_t mode );
static void Demo3( uint8_t mode );
static uint8_t IncDec( int16_t val );

//*************************************************************************************************
// Инициализация таймера, прерывания и задачи управления
//*************************************************************************************************
void DemoInit( void ) {

    //создаем задачу обработки команд
    osThreadNew( TaskDemo, NULL, &task1_attr );
    timer1 = osTimerNew( Timer1CallBack, osTimerPeriodic, NULL, NULL );
    timer2 = osTimerNew( Timer2CallBack, osTimerPeriodic, NULL, NULL );
 }

//*************************************************************************************************
// Задача управления демонстрационным режимом
//*************************************************************************************************
static void TaskDemo( void *argument ) {

    osTimerStart( timer1, 50 );
    osTimerStart( timer2, 90 );
    for ( ;; ) {
        ligth = 1;
        Demo1( demo++ );
        osEventFlagsSet( beep_event, EVN_BEEP_LONG );
        WS2812Show( demo_color );
        if ( demo > 9 )
            demo = 0;
        osDelay( 10000 );
       }
 }

//*************************************************************************************************
// Функция обратного вызова таймера - плавное изменение яркости
//*************************************************************************************************
static void Timer1CallBack( void *arg ) {

    Demo2( demo );
 }

//*************************************************************************************************
// Функция обратного вызова таймера - радиальное переключение цветов 
//*************************************************************************************************
static void Timer2CallBack( void *arg ) {

    Demo3( demo );
 }

//*************************************************************************************************
// Функция статических цветов
//-------------------------------------------------------------------------------------------------
// uint8_t mode - номер режима
//*************************************************************************************************
static void Demo1( uint8_t mode ) {

    uint16_t line, led, offset;

    if ( mode == 0 ) {
        //6 * GREEN
        for ( led = 0; led < CFG_LED_TOTAL_CNT; led++ ) {
            demo_color[led].red = 0;
            demo_color[led].green = BRIGHTNESS;
            demo_color[led].blue = 0;
           }
       }
    if ( mode == 1 ) {
        //6 * RED
        for ( led = 0; led < CFG_LED_TOTAL_CNT; led++ ) {
            demo_color[led].red = BRIGHTNESS;
            demo_color[led].green = 0;
            demo_color[led].blue = 0;
           }
       }
    if ( mode == 2 ) {
        //6 * BLUE
        for ( led = 0; led < CFG_LED_TOTAL_CNT; led++ ) {
            demo_color[led].red = 0;
            demo_color[led].green = 0;
            demo_color[led].blue = BRIGHTNESS;
           }
       }
    if ( mode == 3 ) {
        //6 * WHITE
        for ( led = 0; led < CFG_LED_TOTAL_CNT; led++ ) {
            demo_color[led].red = BRIGHTNESS;
            demo_color[led].green = BRIGHTNESS;
            demo_color[led].blue = BRIGHTNESS;
           }
       }
    if ( mode == 4 ) {
        //2 * GREEN, 2 * RED, 2 * BLUE
        for ( line = 0; line < CFG_LINE_COUNT; line++ ) {
            for ( led = 0; led < CFG_LED_PER_LINE; led++ ) {
                offset = ( line * CFG_LED_PER_LINE ) + led;
                if ( line == 0 || line == 3 ) {
                    demo_color[offset].red   = BRIGHTNESS;
                    demo_color[offset].green = 0;
                    demo_color[offset].blue  = 0;
                   }
                if ( line == 1 || line == 4 ) {
                    demo_color[offset].red   = 0;
                    demo_color[offset].green = BRIGHTNESS;
                    demo_color[offset].blue  = 0;
                   }
                if ( line == 2 || line == 5 ) {
                    demo_color[offset].red   = 0;
                    demo_color[offset].green = 0;
                    demo_color[offset].blue  = BRIGHTNESS;
                   }
               }
           }
       }
 }

//*************************************************************************************************
// Функция плавного изменения яркости
//-------------------------------------------------------------------------------------------------
// uint8_t mode - номер режима
//*************************************************************************************************
static void Demo2( uint8_t mode ) {

    uint16_t led;

    if ( mode == 6 ) {
        ligth = IncDec( ligth );
        for ( led = 0; led < CFG_LED_TOTAL_CNT; led++ ) {
            demo_color[led].red   = ligth;
            demo_color[led].green = 0;
            demo_color[led].blue  = 0;
           }
       }
    if ( mode == 7 ) {
        ligth = IncDec( ligth );
        for ( led = 0; led < CFG_LED_TOTAL_CNT; led++ ) {
            demo_color[led].red   = 0;
            demo_color[led].green = ligth;
            demo_color[led].blue  = 0;
           }
       }
    if ( mode == 8 ) {
        ligth = IncDec( ligth );
        for ( led = 0; led < CFG_LED_TOTAL_CNT; led++ ) {
            demo_color[led].red   = 0;
            demo_color[led].green = 0;
            demo_color[led].blue  = ligth;
           }
       }
    if ( mode == 9 ) {
        ligth = IncDec( ligth );
        for ( led = 0; led < CFG_LED_TOTAL_CNT; led++ ) {
            demo_color[led].red   = ligth;
            demo_color[led].green = ligth;
            demo_color[led].blue  = ligth;
           }
       }
    if ( mode == 6 || mode == 7 || mode == 8 || mode == 9 )
        WS2812Show( demo_color );
 }

//*************************************************************************************************
// Функция радиального переключения цветов
//-------------------------------------------------------------------------------------------------
// uint8_t mode - номер режима
//*************************************************************************************************
static void Demo3( uint8_t mode ) {

    if ( mode == 5 ) {
        //сохраним 6 линейку
        memcpy( (uint8_t *)&demo_backup, (uint8_t *)&demo_color + sizeof( demo_backup ) * 5, sizeof( demo_backup ) );
        //перенос 5-ти линеек, затираем 6 линейку
        memmove( (uint8_t *)&demo_color + sizeof( demo_backup ), (uint8_t *)&demo_color, sizeof( demo_backup ) * 5 );
        //восстановим 6 линейку на место 1-ой
        memcpy( (uint8_t *)&demo_color, (uint8_t *)&demo_backup, sizeof( demo_backup ) );
        WS2812Show( demo_color );
       }
 }

//*************************************************************************************************
// Функция автоматического инкремента/декремента значения: 1 ... 255 ... 1
//-------------------------------------------------------------------------------------------------
// uint16_t val - значение для обработки
//*************************************************************************************************
static uint8_t IncDec( int16_t val ) {

    if ( inc == true ) {
        val += INCDEC;
        if ( val > 255 ) {
            inc = false;
            return 255;
           }
        return val;
       }
    if ( inc == false ) {
        val -= INCDEC;
        if ( val < 1 ) {
            inc = true;
            return 1;
           }
        return val;
       }
    return 0;
 }


//*************************************************************************************************
//
// Модуль управления звуковым сигналом
//
//*************************************************************************************************

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <ctype.h>
#include <stdbool.h>

#include "cmsis_os2.h"
#include "gpio_stm32f10x.h"

#include "led.h"
#include "parse.h"
#include "beep.h"
#include "events.h"

//*************************************************************************************************
// Внешние переменные
//*************************************************************************************************

//*************************************************************************************************
// Локальные константы
//*************************************************************************************************
#define TIME_BEEP_SHORT         80          //длительность короткого звукового сигнала (ms)
#define TIME_BEEP_LONG          300         //длительность длинного звукового сигнала (ms)
#define TIME_BEEP_LONG1         1000        //длительность длинного звукового сигнала (ms)
#define TIME_BEEP_LONG2         2000        //длительность длинного звукового сигнала (ms)

//ID пинов управления индикаторами
typedef enum {
    PIN_BEEP
 } BeepId;
 
//Параметры конфигурирования портов вывода для управления звуковым сигналом
static const GPIO_Config pin_beep[] = {
    { PIN_BEEP, GPIOC, PIN_11, GPIO_OUT_PUSH_PULL, GPIO_MODE_OUT2MHZ, PIN_LOW }
 };

//*************************************************************************************************
// Переменные с внешним доступом
//*************************************************************************************************
osEventFlagsId_t beep_event = NULL;

//*************************************************************************************************
// Локальные переменные
//*************************************************************************************************
static uint8_t beep_cnt = 0;
static osTimerId_t timer_beep = NULL, timer_pause = NULL;

//*************************************************************************************************
// Прототипы локальных функций
//*************************************************************************************************
static void Timer1CallBack( void *arg );
static void Timer2CallBack( void *arg );
static void TaskBeep( void *pvParameters );

//*************************************************************************************************
// Атрибуты объектов RTOS
//*************************************************************************************************
static const osThreadAttr_t task1_attr = {
    .name = "Beep", 
    .stack_size = 128,
    .priority = osPriorityNormal
 };

static const osTimerAttr_t tmr_attr1 = { .name = "Beep" };
static const osTimerAttr_t tmr_attr2 = { .name = "Pause" };
static const osEventFlagsAttr_t evn_attr = { .name = "Beep" };

//*************************************************************************************************
// Инициализация задачи и очереди событий управления индикаторами
//*************************************************************************************************
void BeepInit( void ) {

    //инициализация входов/выходов
    PinInit( pin_beep, SIZE_ARRAY( pin_beep ) );
    //таймер длительности звукового сигнала
    timer_beep = osTimerNew( Timer1CallBack, osTimerOnce, NULL, &tmr_attr1 );
    timer_pause = osTimerNew( Timer2CallBack, osTimerOnce, NULL, &tmr_attr2 );
    //очередь событий
    beep_event = osEventFlagsNew( &evn_attr );
    //создаем задачу
    osThreadNew( TaskBeep, NULL, &task1_attr );
 }

//*************************************************************************************************
// Задача управления звуковым сигналом
//*************************************************************************************************
static void TaskBeep( void *pvParameters ) {

    int32_t event;

    //звуковой сигнал при включении питания
    //osEventFlagsSet( beep_event, EVN_BEEP_SHORT );
    for ( ;; ) {
        event = osEventFlagsWait( beep_event, EVN_BEEP_MASK, osFlagsWaitAny, osWaitForever );
        //исключаем ошибки
        if ( event <= 0 )
            continue;
        if ( event & EVN_BEEP_SHORT && !osTimerIsRunning( timer_beep ) ) {
            osTimerStart( timer_beep, TIME_BEEP_SHORT );
            GPIO_PinWrite( pin_beep[PIN_BEEP].port, pin_beep[PIN_BEEP].num, PIN_HIGH );
           }
        if ( event & EVN_BEEP_LONG ) {
            osTimerStart( timer_beep, TIME_BEEP_LONG );
            GPIO_PinWrite( pin_beep[PIN_BEEP].port, pin_beep[PIN_BEEP].num, PIN_HIGH );
           }
        if ( event & EVN_BEEP_LONG1 ) {
            osTimerStart( timer_beep, TIME_BEEP_LONG1 );
            GPIO_PinWrite( pin_beep[PIN_BEEP].port, pin_beep[PIN_BEEP].num, PIN_HIGH );
           }
        if ( event & EVN_BEEP_SHORT2 ) {
            if ( !beep_cnt )
                beep_cnt = 2;
            osTimerStart( timer_beep, TIME_BEEP_SHORT );
            GPIO_PinWrite( pin_beep[PIN_BEEP].port, pin_beep[PIN_BEEP].num, PIN_HIGH );
           }
        if ( event & EVN_BEEP_SHORT3 ) {
            if ( !beep_cnt )
                beep_cnt = 3;
            osTimerStart( timer_beep, TIME_BEEP_SHORT );
            GPIO_PinWrite( pin_beep[PIN_BEEP].port, pin_beep[PIN_BEEP].num, PIN_HIGH );
           }
       }
 }

//*************************************************************************************************
// Функция обратного вызова таймера - длительности сигнала
//*************************************************************************************************
static void Timer1CallBack( void *arg ) {

    //выключение звукового сигнала
    GPIO_PinWrite( pin_beep[PIN_BEEP].port, pin_beep[PIN_BEEP].num, PIN_LOW );
    if ( beep_cnt )
        osTimerStart( timer_pause, TIME_BEEP_SHORT );
 }

//*************************************************************************************************
// Функция обратного вызова таймера - пауза между сигналами
//*************************************************************************************************
static void Timer2CallBack( void *arg ) {

    if ( --beep_cnt )
        osEventFlagsSet( beep_event, EVN_BEEP_SHORT3 );
 }

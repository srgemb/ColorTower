
//*************************************************************************************************
//
// Модуль декодирования протокола IR NEC пульта дистанционного управления
// https://led-displays.ru/ir/nec_protocol.html
//
//*************************************************************************************************

#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <stdbool.h>

#include "cmsis_os2.h"
#include "stm32f10x.h"

#include "ir_nec.h"
#include "ports.h"
#include "parse.h"
#include "events.h"
#include "control.h"

//*************************************************************************************************
// Внешние переменные
//*************************************************************************************************
extern ModeCntrl mode_ctrl;

//*************************************************************************************************
// Переменные с внешним доступом
//*************************************************************************************************

//*************************************************************************************************
// Локальные константы
//*************************************************************************************************
#define TIME_PAUSE_IR       120             //время отсутстия пакетов данных (ms)

//период повторения кода удержания кнопки 180 ms
//кол-во удержаний для включения дополнительного режима 5 повторов = 1 сек удержания кнопки

#define KEY_OK_HOLD         11              //сохранения параметров (11 * 180 = 1,9 сек)
#define KEY_HASH_HOLD       11              //вкл подавленния шумов (11 * 180 = 1,9 сек)
#define KEY_STAR_HOLD       16              //выкл уст-ва


//структура данных протокола IR NEC
typedef struct {
	uint8_t addr;                           //код адреса прямой
	uint8_t cmd;                            //код команды прямой
	uint8_t addr_inv;                       //код адреса инверсный
	uint8_t cmd_inv;                        //код команды инверсный
	uint8_t repeat;
 } NEC;

static NEC nec;

//*************************************************************************************************
// Локальные переменные
//*************************************************************************************************
static int8_t data_cnt;
static uint8_t ir_stat;
static uint16_t count;
static uint8_t init_seq;
static uint8_t prev_cmd = 0;

static osTimerId_t timer_pause = NULL;
static osEventFlagsId_t irnec_event = NULL;

//*************************************************************************************************
// Атрибуты объектов RTOS
//*************************************************************************************************
static const osThreadAttr_t task1_attr = {
    .name = "IRNec", 
    .stack_size = 128,
    .priority = osPriorityNormal
 };

static const osTimerAttr_t tmr_attr1 = { .name = "IRPause" };
static const osEventFlagsAttr_t evn_attr = { .name = "IRNec" };

//*************************************************************************************************
// Прототипы локальных функций
//*************************************************************************************************
static void Timer1CallBack( void *arg );
static void TaskNec( void *pvParameters );
static void SendMessage( bool mode );
static void RecvStop( void );

//*************************************************************************************************
// Инициализация TIMER1, EXTI
//*************************************************************************************************
void IRNecInit( void ) {

    EXTI_InitTypeDef exti;
    GPIO_InitTypeDef gpio;
    TIM_TimeBaseInitTypeDef tim;

    RCC_APB2PeriphClockCmd( RCC_APB2Periph_TIM1, ENABLE );

    GPIO_StructInit( &gpio );
    gpio.GPIO_Pin = GPIO_Pin_12;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init( GPIOC, &gpio );

    //инициализация прерывания от внешнего входа (IR PC12)
    EXTI_StructInit( &exti );
    exti.EXTI_Line = EXTI_Line12;
    exti.EXTI_Mode = EXTI_Mode_Interrupt;
    //прерывание по фронту/спаду импульса
    exti.EXTI_Trigger = EXTI_Trigger_Rising_Falling;
    exti.EXTI_LineCmd = ENABLE;
    EXTI_Init( &exti );
    GPIO_EXTILineConfig( GPIO_PortSourceGPIOC, GPIO_PinSource12 );
    //разрешение прерывания
    NVIC_SetPriority( EXTI15_10_IRQn, 9 );
    NVIC_EnableIRQ( EXTI15_10_IRQn );

    //период таймера 100 kHz
    TIM_TimeBaseStructInit( &tim );
    tim.TIM_CounterMode = TIM_CounterMode_Up;
    tim.TIM_Prescaler = 720 - 1;
    tim.TIM_Period = 65535 - 1;
    tim.TIM_RepetitionCounter = 0;
    tim.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit( TIM1, &tim );
    TIM_ClearITPendingBit( TIM1, TIM_IT_Update );
    TIM_ITConfig( TIM1, TIM_IT_Update, ENABLE );

    //таймер 
    timer_pause = osTimerNew( Timer1CallBack, osTimerOnce, NULL, &tmr_attr1 );
    //очередь событий
    irnec_event = osEventFlagsNew( &evn_attr );
    //создаем задачу
    osThreadNew( TaskNec, NULL, &task1_attr );
 }

//*************************************************************************************************
// Задача обработки шагов декодирования протокола
//*************************************************************************************************
static void TaskNec( void *pvParameters ) {

    int32_t event;

    for ( ;; ) {
        event = osEventFlagsWait( irnec_event, EVN_IRNEC_MASK, osFlagsWaitAny, osWaitForever );
        if ( event > 0 && ( event & EVN_IRNEC_DECODE || event & EVN_IRNEC_REPEATE ) )
            osTimerStart( timer_pause, TIME_PAUSE_IR );
       }
 }
 
//*************************************************************************************************
// Функция обратного вызова таймера - определение отпусание кнопки пульта ДУ
//*************************************************************************************************
static void Timer1CallBack( void *arg ) {

    SendMessage( true );
 }

//*************************************************************************************************
// Функция обработки прерывания от IR приемника
//*************************************************************************************************
void EXTI15_10_IRQHandler( void ) {

    if ( EXTI_GetITStatus( EXTI_Line12 ) ) {
        EXTI_ClearITPendingBit( EXTI_Line12 );
        //запуск таймера
        if ( !( TIM1->CR1 & TIM_CR1_CEN ) ) {
            TIM_Cmd( TIM1, ENABLE );
            TIM_SetCounter( TIM1, 0 );
           }
        //текущее значение счетчика таймера
        count = TIM_GetCounter( TIM1 );
        TIM_SetCounter( TIM1, 0 );
        ir_stat = GPIO_ReadInputDataBit( GPIOC, GPIO_Pin_12 );
        //определение первого сегмента DATA = 0, t = 8.5 - 10 ms
        if ( ir_stat && count > 850 && count < 1000 ) {
            init_seq = 1;
           }
        //определение второго сегмента DATA = 1, t = 4.2 - 4.8 ms
        if ( !ir_stat && count > 420 && count < 480 && init_seq ) {
            data_cnt = -1;
            nec.repeat = 0;
            init_seq = 0;
           }
        //определени пакета повтора DATA = 1, t = 2.0 - 2.6 ms
        if ( !ir_stat && count > 200 && count < 260 && init_seq ) {
            data_cnt = -1;
            init_seq = 0;
            if ( nec.repeat < UINT8_MAX )
                nec.repeat++;
            //удержание кнопки пульта
            SendMessage( false );
            osEventFlagsSet( irnec_event, EVN_IRNEC_REPEATE );
           }
        //данные пакета, первый импульс модуляции 562 us, t = 0.4 - 0.7 ms
        if ( ir_stat && count > 40 && count < 70 ) {
            data_cnt++;
           }
        //данные пакета, пауза в модуляции 1687 us, t = 0.4 - 1.8 ms, логическая "1"
        if ( !ir_stat && count > 40 && count < 180 ) {
            switch ( data_cnt / 8 ) {
                case 0:
                    if ( count > 100 )
                        nec.addr |= ( 1 << ( data_cnt % 8 ) );
                    else nec.addr &= ~( 1 << ( data_cnt % 8 ) );
                    break;
                case 1:
                    if ( count > 100 )
                        nec.addr_inv |= ( 1 << ( data_cnt % 8 ) );
                    else nec.addr_inv &= ~( 1 << ( data_cnt % 8 ) );
                    break;
                case 2:
                    if ( count > 100 )
                        nec.cmd |= ( 1 << ( data_cnt % 8 ) );
                    else nec.cmd &= ~( 1 << ( data_cnt % 8 ) );
                    break;
                case 3:
                    if ( count > 100 )
                        nec.cmd_inv |= ( 1 << ( data_cnt % 8 ) );
                    else nec.cmd_inv &= ~( 1 << ( data_cnt % 8 ) );
                    break;
                default:
                    break;
                }
           }
        //декодирование завершено
        if ( data_cnt == 32 )
            osEventFlagsSet( irnec_event, EVN_IRNEC_DECODE );
       }
 }

//*************************************************************************************************
// Функция обработки нажатия/удержания клавиши
//*************************************************************************************************
static void SendMessage( bool mode ) {

    uint32_t data;

    if ( mode == true ) {
        //сработал таймер паузы в приеме команд, формируем сообщение для отправки
        if ( prev_cmd != nec.cmd ) {
            prev_cmd = 0;
            data = EVN_CNTRL_EXEC | ( nec.repeat << 8 ) | nec.cmd;
            osEventFlagsSet( ctrl_event, data );
            nec.addr = nec.addr_inv = 0;
            nec.cmd = nec.cmd_inv = 0;
            nec.repeat = init_seq = 0;
            //останов таймера
            TIM_Cmd( TIM1, DISABLE );
           }
        //выполнено отпускание кнопки после удержания
        else prev_cmd = 0;
       }
    else {
        //выполняется удержание клавиши
        if ( nec.cmd == KEY_OK && nec.repeat >= KEY_OK_HOLD ) {
            //сохранение параметров
            prev_cmd = nec.cmd; //фиксируем код удерживаемой клавиши
            osTimerStop( timer_pause );
            osEventFlagsSet( ctrl_event, EVN_CNTRL_SAVE );
            RecvStop();
           }
        if ( nec.cmd == KEY_STAR && nec.repeat >= KEY_STAR_HOLD ) {
            //выкл уст-ва
            prev_cmd = nec.cmd; //фиксируем код удерживаемой клавиши
            osTimerStop( timer_pause );
            osEventFlagsSet( ctrl_event, EVN_CNTRL_OFF );
            RecvStop();
           }
        if ( nec.cmd == KEY_HASH && mode_ctrl != CNTRL_MODE_OFF && nec.repeat >= KEY_HASH_HOLD ) {
            //вкл режима подавления шумов
            prev_cmd = nec.cmd; //фиксируем код удерживаемой клавиши
            osTimerStop( timer_pause );
            osEventFlagsSet( ctrl_event, EVN_CNTRL_NOISE );
            RecvStop();
           }
        if ( nec.cmd == KEY_HASH && mode_ctrl == CNTRL_MODE_OFF && nec.repeat >= KEY_HASH_HOLD ) {
            //установка параметров по умолчанию
            prev_cmd = nec.cmd; //фиксируем код удерживаемой клавиши
            osTimerStop( timer_pause );
            osEventFlagsSet( ctrl_event, EVN_CNTRL_PARAM );
            RecvStop();
           }
       }
 }

//*************************************************************************************************
// Функция завершения декодирования при удержании кнопки
//*************************************************************************************************
static void RecvStop( void ) {

    nec.addr = nec.addr_inv = 0;
    nec.repeat = init_seq = 0;
    //останов таймера
    TIM_Cmd( TIM1, DISABLE );
 }

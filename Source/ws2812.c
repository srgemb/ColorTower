
//*************************************************************************************************
//
// Модуль управления RGB LED индикаторами WS2812
// 
// Биты передаются в следующей последовательности: зелёный - красный - синий
// Под каждый бит отводится определённое время — 1.25 микросекунды.
//
// Если мы передаём ноль, то сначала мы устанавливаем высокий уровень сигнала, держим его в таком 
// состоянии 0.35 микросекунды (допускается отклонение 150 наносекунд или 0.15 микросекунды).
// По прошествии данного времени мы устанавливаем на ножке низкий уровень и держим его до передачи 
// следующего бита 0.9 микросекунды (допускается такое же отклонение — 150 наносекунд)
//
// Единица передаётся наоборот. Мы также устанавливаем высокий уровень, ждём 0.9 микросекунды 
// (отклонение то же), затем опускаем уровень, ждём 0.35 микросекунды (отклонение такое же — 150 
// наносекунд)
//
// Если мы передали этим способом 24 бита и на этом не остановились и начали передавать ещё 24 бита,
// то следующие 24 бита будут обработаны следующим светодиодом и так будет до тех пор, пока мы 
// после передачи последних 24 бит не подождём определённое время. А определённое время это — 50 
// микросекунд и более. Вот тогда уже принятые 24 бита первый светодиод никому не передаст и все 
// светодиоды засветятся тем цветом, который они приняли последний. 
// И если мы начнём что-то передавать дальше — то это будет уже порция для следующей фазы свечения 
// светодиодов.
//
//*************************************************************************************************

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include <stdio.h>

#include "cmsis_os2.h"
#include "stm32f10x.h"
#include "gpio_stm32f10x.h"
#include "stm32f10x_dma.h"

#include "main.h"
#include "ports.h"
#include "parse.h"
#include "ws2812.h"
#include "events.h"
#include "control.h"

#include "uart.h"

#include "led.h"
#include "check.h"

//*************************************************************************************************
// Внешние переменные
//*************************************************************************************************
extern ModeCntrl mode_ctrl;

//*************************************************************************************************
// Переменные с внешним доступом
//*************************************************************************************************
osThreadId_t rgb_task = NULL;
osEventFlagsId_t rgb_event = NULL;

//*************************************************************************************************
// Локальные константы
//*************************************************************************************************
#define PWM_POLARITY_INV        1

#define TIME_PERIOD_PWM         90                  //период таймера 800 kHz

#define WS2812B_0_VAL           ( TIME_PERIOD_PWM / 3 )
#define WS2812B_1_VAL           ( ( TIME_PERIOD_PWM / 3 ) * 2 )

#define MAX_LEVEL               255                 //максимальный уровень яркости
#define MAX_VALUE               65025               //делитель для расчета уровня яркости

#if PWM_POLARITY_INV == 1
#define PWM_POLARITY_MODE       TIM_OCPolarity_Low
#else
#define PWM_POLARITY_MODE       TIM_OCPolarity_High
#endif

//ID PWM выходов
typedef enum {
    DATA_PWM1,       //выход PWM1 TIM2-CH1
    DATA_PWM2,       //выход PWM2 TIM2-CH2
    DATA_PWM3,       //выход PWM3 TIM5-CH1
    DATA_PWM4,       //выход PWM4 TIM5-CH2
    DATA_PWM5,       //выход PWM5 TIM5-CH3
    DATA_PWM6        //выход PWM6 TIM5-CH4
 } PWMId;

//Параметры конфигурирования выходов PWM
static const GPIO_Config data_pwm[] = {
    { DATA_PWM1, GPIOA, PIN_15, GPIO_AF_PUSHPULL, GPIO_MODE_OUT50MHZ, PIN_ALT }, //выход PWM1 TIM2-CH1
    { DATA_PWM2, GPIOB, PIN_3,  GPIO_AF_PUSHPULL, GPIO_MODE_OUT50MHZ, PIN_ALT }, //выход PWM2 TIM2-CH2
    { DATA_PWM3, GPIOA, PIN_0,  GPIO_AF_PUSHPULL, GPIO_MODE_OUT50MHZ, PIN_ALT }, //выход PWM3 TIM5-CH1
    { DATA_PWM4, GPIOA, PIN_1,  GPIO_AF_PUSHPULL, GPIO_MODE_OUT50MHZ, PIN_ALT }, //выход PWM4 TIM5-CH2
    { DATA_PWM5, GPIOA, PIN_2,  GPIO_AF_PUSHPULL, GPIO_MODE_OUT50MHZ, PIN_ALT }, //выход PWM5 TIM5-CH3
    { DATA_PWM6, GPIOA, PIN_3,  GPIO_AF_PUSHPULL, GPIO_MODE_OUT50MHZ, PIN_ALT }  //выход PWM6 TIM5-CH4
 };

//*************************************************************************************************
// Локальные переменные
//*************************************************************************************************
static uint8_t ws_exec = 0x00;  //флаги занятости PWM
static bool ws_update = false;  //признак наличия новых данных
static bool ws_lock = false;    //признак блокировки вывода данных на RGB ленты
static uint32_t r_level, g_level, b_level;

static osSemaphoreId_t ws_busy;

#pragma pack( push, 1 )

//общий буфер RGB для всех линеек 3 * 6 * 33 = 594
static LRGB color_data[CFG_LINE_COUNT * CFG_LED_PER_LINE];

//буфер данных PWM для одной линейки
static PWM_GRB dma_buffer[CFG_LINE_COUNT][SIZE_DMA_BUFF];

#pragma pack( pop )

//*************************************************************************************************
// Атрибуты объектов RTOS
//*************************************************************************************************
static const osThreadAttr_t task1_attr = {
    .name = "WS2812", 
    .stack_size = 256,
    .priority = osPriorityAboveNormal
 };

static const osEventFlagsAttr_t evn_attr = { .name = "WS2812" };
static const osSemaphoreAttr_t sem_attr = { .name = "WS2812" };

//*************************************************************************************************
// Прототипы локальных функций
//*************************************************************************************************
static void TaskWSCtrl( void *argument );

static void Timer1Init( uint8_t *ptr1, uint8_t *ptr2 );
static void Timer2Init( uint8_t *ptr1, uint8_t *ptr2, uint8_t *ptr3, uint8_t *ptr4 );
static void PWMStart( PWMId pwm );
static void WS2812Data( LRGB *rgb );
static void CreatePWMData( PWM_GRB *pwm, LRGB *rgb );
static void EndTransfer( void );

//*************************************************************************************************
// Инициализация таймера, прерывания и задачи управления
//*************************************************************************************************
void WS2812Init( void ) {

    //инициализация выходов
    PinInit( data_pwm, SIZE_ARRAY( data_pwm ) );
    //инициализация таймеров
    Timer1Init( (uint8_t *)&dma_buffer[DATA_PWM1], (uint8_t *)&dma_buffer[DATA_PWM2] );
    Timer2Init( (uint8_t *)&dma_buffer[DATA_PWM3], (uint8_t *)&dma_buffer[DATA_PWM4], 
                (uint8_t *)&dma_buffer[DATA_PWM5], (uint8_t *)&dma_buffer[DATA_PWM6] );
    //установка общего уровня яркости
    WS2812Brightness( MAX_LEVEL );
    //семафор блокировки, начальное состояние: семафор = 1 - доступен
    ws_busy = osSemaphoreNew( 1, 1, &sem_attr );
    //очередь событий
    rgb_event = osEventFlagsNew( &evn_attr );
    //создаем задачу обработки команд
    rgb_task = osThreadNew( TaskWSCtrl, NULL, &task1_attr );
 }

//*************************************************************************************************
// Задача управления 
//*************************************************************************************************
static void TaskWSCtrl( void *argument ) {

    int32_t event;

    WS2812Show( NULL );
    for ( ;; ) {
        event = osEventFlagsWait( rgb_event, EVN_RGB_MASK, osFlagsWaitAny, osWaitForever );
        if ( event < 0 )
            continue;
        if ( event == EVN_RGB_SHOW ) {
            AU_PIN_SET( PIN_CHK4 ); //начало подготовки RGB данных
            if ( ws_exec ) {
                //предыдущие данные еще не переданы
                osEventFlagsSet( audio_event, EVN_AUDIO_START );
               }
            else {
                if ( ws_update == false ) {
                    //новых данных нет
                    osEventFlagsSet( audio_event, EVN_AUDIO_START );
                   }
                //подготовка PWM-RGB данных и запуск вывода
                else WS2812Data( color_data );
               }
            //вывод завершен, продолжаем сэмплирование аудиосигнала
            AU_PIN_CLR( PIN_CHK4 ); //завершение подготовки RGB данных
           }
        if ( event == EVN_RGB_SHOW1 )
            PWMStart( DATA_PWM1 );
        if ( event == EVN_RGB_SHOW2 )
            PWMStart( DATA_PWM2 );
        if ( event == EVN_RGB_SHOW3 )
            PWMStart( DATA_PWM3 );
        if ( event == EVN_RGB_SHOW4 )
            PWMStart( DATA_PWM4 );
        if ( event == EVN_RGB_SHOW5 )
            PWMStart( DATA_PWM5 );
        if ( event == EVN_RGB_SHOW6 )
            PWMStart( DATA_PWM6 );
        if ( event == EVN_RGB_END )
            EndTransfer();
       }
 }

//*************************************************************************************************
// Функция инициализации TIMER2-PWM для ленты светодиодов № 1,2
//-------------------------------------------------------------------------------------------------
// uint8_t *ptr1 - указатель на массив данны для вывода на ленту № 1
// uint8_t *ptr2 - указатель на массив данны для вывода на ленту № 2
//*************************************************************************************************
static void Timer1Init( uint8_t *ptr1, uint8_t *ptr2 ) {

    DMA_InitTypeDef dma;
    TIM_OCInitTypeDef tim_oc;
    TIM_TimeBaseInitTypeDef timer;

    //включаем тактирование DMA1
    RCC_AHBPeriphClockCmd( RCC_AHBPeriph_DMA1, ENABLE );

    //переназначение выходов TIMER2: CH1-PA15, CH2-PB3 
    GPIO_AFConfigure( AFIO_TIM2_REMAP_PARTIAL_1 );
    //включаем тактирование TIMER2
    RCC_APB1PeriphClockCmd( RCC_APB1Periph_TIM2, ENABLE );

    //настройка TIMER2
    timer.TIM_Prescaler = 0;
    timer.TIM_Period = TIME_PERIOD_PWM - 1;
    timer.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit( TIM2, &timer );
    //конфигурируем PWM - TIM2-CH2 DMA-Channel7 - PB3
    tim_oc.TIM_OCMode = TIM_OCMode_PWM1;
    tim_oc.TIM_OutputState = TIM_OutputState_Enable;
    tim_oc.TIM_Pulse = 0; //значение PWM
    tim_oc.TIM_OCPolarity = PWM_POLARITY_MODE;
    TIM_OC1Init( TIM2, &tim_oc );
    TIM_OC2Init( TIM2, &tim_oc );
    //регистры таймера с буферизацией
    TIM_OC1PreloadConfig( TIM2, TIM_OCPreload_Enable );
    TIM_OC2PreloadConfig( TIM2, TIM_OCPreload_Enable );
    
    //настройка канала TIM2-CH1 DMA1-Channel5 - PWM1
    DMA_StructInit( &dma );
    dma.DMA_PeripheralBaseAddr  = (uint32_t)&TIM2->CCR1;            //начальный адрес регистра периферии
    dma.DMA_MemoryBaseAddr      = (uint32_t)ptr1;                   //адрес начала буфера памяти
    dma.DMA_BufferSize          = SIZE_DMA_BUFF_BYTE;               //размер буфера памяти
    dma.DMA_DIR                 = DMA_DIR_PeripheralDST;            //из памяти в периферию
    dma.DMA_PeripheralInc       = DMA_PeripheralInc_Disable;        //адрес периферии автоматически не увеличивается
    dma.DMA_MemoryInc           = DMA_MemoryInc_Enable;             //адрес памяти автоматически увеличивается
    dma.DMA_PeripheralDataSize  = DMA_PeripheralDataSize_HalfWord;  //регистр переферии 16 бит
    dma.DMA_MemoryDataSize      = DMA_MemoryDataSize_Byte;          //регистр данных в байтах
    dma.DMA_Mode                = DMA_Mode_Normal;                  //счётчик нужно взводить программно
    dma.DMA_Priority            = DMA_Priority_Low;                 //приоритета для настраиваемого канала
    dma.DMA_M2M                 = DMA_M2M_Disable;                  //передача между памятью и периферией
    DMA_Init( DMA1_Channel5, &dma );

    //разрешить запрос DMA1-Channel5
    TIM_DMACmd( TIM2, TIM_DMA_CC1, ENABLE );
    //разрешение прерывания от DMA1-Channel5
    DMA_ITConfig( DMA1_Channel5, DMA_IT_TC, ENABLE );
    //настройка прерывания от DMA1-Channel5
    NVIC_SetPriority( DMA1_Channel5_IRQn, 3 );
    NVIC_EnableIRQ( DMA1_Channel5_IRQn );

    //настройка канала TIM2-CH2 DMA1-Channel7 - PWM2
    DMA_StructInit( &dma );
    dma.DMA_PeripheralBaseAddr  = (uint32_t)&TIM2->CCR2;            //начальный адрес регистра периферии
    dma.DMA_MemoryBaseAddr      = (uint32_t)ptr2;                   //адрес начала буфера памяти
    dma.DMA_BufferSize          = SIZE_DMA_BUFF_BYTE;               //размер буфера памяти
    dma.DMA_DIR                 = DMA_DIR_PeripheralDST;            //из памяти в периферию
    dma.DMA_PeripheralInc       = DMA_PeripheralInc_Disable;        //адрес периферии автоматически не увеличивается
    dma.DMA_MemoryInc           = DMA_MemoryInc_Enable;             //адрес памяти автоматически увеличивается
    dma.DMA_PeripheralDataSize  = DMA_PeripheralDataSize_HalfWord;  //регистр переферии 16 бит
    dma.DMA_MemoryDataSize      = DMA_MemoryDataSize_Byte;          //регистр данных в байтах
    dma.DMA_Mode                = DMA_Mode_Normal;                  //счётчик нужно взводить программно
    dma.DMA_Priority            = DMA_Priority_Medium;              //приоритета для настраиваемого канала
    dma.DMA_M2M                 = DMA_M2M_Disable;                  //передача между памятью и периферией
    DMA_Init( DMA1_Channel7, &dma );

    //разрешить запрос DMA1-Channel7
    TIM_DMACmd( TIM2, TIM_DMA_CC2, ENABLE );
    //разрешение прерывания от DMA1-Channel7
    DMA_ITConfig( DMA1_Channel7, DMA_IT_TC, ENABLE );
    //настройка прерывания от DMA1-Channel7
    NVIC_SetPriority( DMA1_Channel7_IRQn, 4 );
    NVIC_EnableIRQ( DMA1_Channel7_IRQn );
 }

//*************************************************************************************************
// Функция инициализации TIMER5-PWM для ленты светодиодов № 3,4,5,6
//-------------------------------------------------------------------------------------------------
// uint8_t *ptr1 - указатель на массив данны для вывода на ленту № 3
// uint8_t *ptr2 - указатель на массив данны для вывода на ленту № 4
// uint8_t *ptr3 - указатель на массив данны для вывода на ленту № 5
// uint8_t *ptr4 - указатель на массив данны для вывода на ленту № 6
//*************************************************************************************************
static void Timer2Init( uint8_t *ptr1, uint8_t *ptr2, uint8_t *ptr3, uint8_t *ptr4 ) {

    DMA_InitTypeDef dma;
    TIM_OCInitTypeDef tim_oc;
    TIM_TimeBaseInitTypeDef timer;

    memset( dma_buffer, 0x00, sizeof( dma_buffer ) );
    //включаем тактирование DMA2
    RCC_AHBPeriphClockCmd( RCC_AHBPeriph_DMA2, ENABLE );
    //включаем тактирование TIMER5
    RCC_APB1PeriphClockCmd( RCC_APB1Periph_TIM5, ENABLE );

    //настройка TIMER5
    timer.TIM_Prescaler = 0;
    timer.TIM_Period = TIME_PERIOD_PWM - 1;
    timer.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit( TIM5, &timer );
    //конфигурируем PWM, режим - PWM1
    tim_oc.TIM_OCMode = TIM_OCMode_PWM1;
    tim_oc.TIM_OutputState = TIM_OutputState_Enable;
    tim_oc.TIM_Pulse = 0; //значение PWM
    tim_oc.TIM_OCPolarity = PWM_POLARITY_MODE;
    TIM_OC1Init( TIM5, &tim_oc );
    TIM_OC2Init( TIM5, &tim_oc );
    TIM_OC3Init( TIM5, &tim_oc );
    TIM_OC4Init( TIM5, &tim_oc );
    //регистры таймера с буферизацией
    TIM_OC1PreloadConfig( TIM5, TIM_OCPreload_Enable );
    TIM_OC2PreloadConfig( TIM5, TIM_OCPreload_Enable );
    TIM_OC3PreloadConfig( TIM5, TIM_OCPreload_Enable );
    TIM_OC4PreloadConfig( TIM5, TIM_OCPreload_Enable );
    
    //настройка канала TIM5-CH1 DMA2-Channel5 - PWM3
    DMA_StructInit( &dma );
    dma.DMA_PeripheralBaseAddr  = (uint32_t)&TIM5->CCR1;            //начальный адрес регистра периферии
    dma.DMA_MemoryBaseAddr      = (uint32_t)ptr1;                   //адрес начала буфера памяти
    dma.DMA_BufferSize          = SIZE_DMA_BUFF_BYTE;               //размер буфера памяти
    dma.DMA_DIR                 = DMA_DIR_PeripheralDST;            //из памяти в периферию
    dma.DMA_PeripheralInc       = DMA_PeripheralInc_Disable;        //адрес периферии автоматически не увеличивается
    dma.DMA_MemoryInc           = DMA_MemoryInc_Enable;             //адрес памяти автоматически увеличивается
    dma.DMA_PeripheralDataSize  = DMA_PeripheralDataSize_HalfWord;  //регистр переферии 16 бит
    dma.DMA_MemoryDataSize      = DMA_MemoryDataSize_Byte;          //регистр данных в байтах
    dma.DMA_Mode                = DMA_Mode_Normal;                  //счётчик нужно взводить программно
    dma.DMA_Priority            = DMA_Priority_Low;                 //приоритета для настраиваемого канала
    dma.DMA_M2M                 = DMA_M2M_Disable;                  //передача между памятью и периферией
    DMA_Init( DMA2_Channel5, &dma );

    //разрешить запрос DMA2-Channel5
    TIM_DMACmd( TIM5, TIM_DMA_CC1, ENABLE );
    //разрешение прерывания от DMA2-Channel5
    DMA_ITConfig( DMA2_Channel5, DMA_IT_TC, ENABLE );

    //настройка канала TIM5-CH2 DMA2-Channel4 - PWM4
    DMA_StructInit( &dma );
    dma.DMA_PeripheralBaseAddr  = (uint32_t)&TIM5->CCR2;            //начальный адрес регистра периферии
    dma.DMA_MemoryBaseAddr      = (uint32_t)ptr2;                   //адрес начала буфера памяти
    dma.DMA_BufferSize          = SIZE_DMA_BUFF_BYTE;               //размер буфера памяти
    dma.DMA_DIR                 = DMA_DIR_PeripheralDST;            //из памяти в периферию
    dma.DMA_PeripheralInc       = DMA_PeripheralInc_Disable;        //адрес периферии автоматически не увеличивается
    dma.DMA_MemoryInc           = DMA_MemoryInc_Enable;             //адрес памяти автоматически увеличивается
    dma.DMA_PeripheralDataSize  = DMA_PeripheralDataSize_HalfWord;  //регистр переферии 16 бит
    dma.DMA_MemoryDataSize      = DMA_MemoryDataSize_Byte;          //регистр данных в байтах
    dma.DMA_Mode                = DMA_Mode_Normal;                  //счётчик нужно взводить программно
    dma.DMA_Priority            = DMA_Priority_Medium;              //приоритета для настраиваемого канала
    dma.DMA_M2M                 = DMA_M2M_Disable;                  //передача между памятью и периферией
    DMA_Init( DMA2_Channel4, &dma );

    //разрешить запрос DMA2-Channel4
    TIM_DMACmd( TIM5, TIM_DMA_CC2, ENABLE );
    //разрешение прерывания от DMA2-Channel3
    DMA_ITConfig( DMA2_Channel4, DMA_IT_TC, ENABLE );

    //настройка прерывания от DMA2-Channel5
    NVIC_SetPriority( DMA2_Channel4_5_IRQn, 5 );
    NVIC_EnableIRQ( DMA2_Channel4_5_IRQn );

    //настройка канала TIM5-CH3 DMA2-Channel2 - PWM5
    DMA_StructInit( &dma );
    dma.DMA_PeripheralBaseAddr  = (uint32_t)&TIM5->CCR3;            //начальный адрес регистра периферии
    dma.DMA_MemoryBaseAddr      = (uint32_t)ptr3;                   //адрес начала буфера памяти
    dma.DMA_BufferSize          = SIZE_DMA_BUFF_BYTE;               //размер буфера памяти
    dma.DMA_DIR                 = DMA_DIR_PeripheralDST;            //из памяти в периферию
    dma.DMA_PeripheralInc       = DMA_PeripheralInc_Disable;        //адрес периферии автоматически не увеличивается
    dma.DMA_MemoryInc           = DMA_MemoryInc_Enable;             //адрес памяти автоматически увеличивается
    dma.DMA_PeripheralDataSize  = DMA_PeripheralDataSize_HalfWord;  //регистр переферии 16 бит
    dma.DMA_MemoryDataSize      = DMA_MemoryDataSize_Byte;          //регистр данных в байтах
    dma.DMA_Mode                = DMA_Mode_Normal;                  //счётчик нужно взводить программно
    dma.DMA_Priority            = DMA_Priority_High;                //приоритета для настраиваемого канала
    dma.DMA_M2M                 = DMA_M2M_Disable;                  //передача между памятью и периферией
    DMA_Init( DMA2_Channel2, &dma );

    //разрешить запрос DMA2-Channel2
    TIM_DMACmd( TIM5, TIM_DMA_CC3, ENABLE );
    //разрешение прерывания от DMA2-Channel2
    DMA_ITConfig( DMA2_Channel2, DMA_IT_TC, ENABLE );
    //настройка прерывания от DMA2-Channel2
    NVIC_SetPriority( DMA2_Channel2_IRQn, 6 );
    NVIC_EnableIRQ( DMA2_Channel2_IRQn );

    //настройка канала TIM5-CH4 DMA2-Channel1 - PWM6
    DMA_StructInit( &dma );
    dma.DMA_PeripheralBaseAddr  = (uint32_t)&TIM5->CCR4;            //начальный адрес регистра периферии
    dma.DMA_MemoryBaseAddr      = (uint32_t)ptr4;                   //адрес начала буфера памяти
    dma.DMA_BufferSize          = SIZE_DMA_BUFF_BYTE;               //размер буфера памяти
    dma.DMA_DIR                 = DMA_DIR_PeripheralDST;            //из памяти в периферию
    dma.DMA_PeripheralInc       = DMA_PeripheralInc_Disable;        //адрес периферии автоматически не увеличивается
    dma.DMA_MemoryInc           = DMA_MemoryInc_Enable;             //адрес памяти автоматически увеличивается
    dma.DMA_PeripheralDataSize  = DMA_PeripheralDataSize_HalfWord;  //регистр переферии 16 бит
    dma.DMA_MemoryDataSize      = DMA_MemoryDataSize_Byte;          //регистр данных в байтах
    dma.DMA_Mode                = DMA_Mode_Normal;                  //счётчик нужно взводить программно
    dma.DMA_Priority            = DMA_Priority_VeryHigh;            //приоритета для настраиваемого канала
    dma.DMA_M2M                 = DMA_M2M_Disable;                  //передача между памятью и периферией
    DMA_Init( DMA2_Channel1, &dma );

    //разрешить запрос DMA2-Channel1
    TIM_DMACmd( TIM5, TIM_DMA_CC4, ENABLE );
    //разрешение прерывания от DMA2-Channel1
    DMA_ITConfig( DMA2_Channel1, DMA_IT_TC, ENABLE );
    //настройка прерывания от DMA2-Channel1
    NVIC_SetPriority( DMA2_Channel1_IRQn, 7 );
    NVIC_EnableIRQ( DMA2_Channel1_IRQn );
 }

//*************************************************************************************************
// Обработка прерывания TIMER2-CH4 - DMA1-Channel5, управление лентой светодиодов № 1
//*************************************************************************************************
void DMA1_Channel5_Event( uint32_t events ) {

    //сброс флагов прерывания выполняется в DMAx_Channelx_IRQHandler
    //передача буфера завершена выкл DMA1 - Channel5
    DMA_Cmd( DMA1_Channel5, DISABLE );
    //останов таймера
    TIM_Cmd( TIM2, DISABLE );
    osEventFlagsSet( rgb_event, EVN_RGB_SHOW2 );
 }

//*************************************************************************************************
// Обработка прерывания TIMER2-CH1 - DMA1-Channel7, управление лентой светодиодов № 2
//*************************************************************************************************
void DMA1_Channel7_Event( uint32_t events ) {

    //сброс флагов прерывания выполняется в DMAx_Channelx_IRQHandler
    //передача буфера завершена выкл DMA1 - Channel7
    DMA_Cmd( DMA1_Channel7, DISABLE );
    //останов таймера
    TIM_Cmd( TIM2, DISABLE );
    osEventFlagsSet( rgb_event, EVN_RGB_SHOW3 );
 }

//*************************************************************************************************
// Обработка прерывания TIMER5-CH1 - DMA2-Channel5, управление лентой светодиодов № 3
//*************************************************************************************************
void DMA2_Channel5_Event( uint32_t events ) {

    //сброс флагов прерывания выполняется в DMAx_Channelx_IRQHandler
    //передача буфера завершена выкл DMA2 - Channel5
    DMA_Cmd( DMA2_Channel5, DISABLE );
    //останов таймера
    TIM_Cmd( TIM5, DISABLE );
    osEventFlagsSet( rgb_event, EVN_RGB_SHOW4 );
 }

//*************************************************************************************************
// Обработка прерывания TIMER5-CH2 - DMA2-Channel4, управление лентой светодиодов № 4
//*************************************************************************************************
void DMA2_Channel4_Event( uint32_t events ) {

    //сброс флагов прерывания выполняется в DMAx_Channelx_IRQHandler
    //передача буфера завершена выкл DMA1 - Channel4
    DMA_Cmd( DMA2_Channel4, DISABLE );
    //останов таймера
    TIM_Cmd( TIM5, DISABLE );
    osEventFlagsSet( rgb_event, EVN_RGB_SHOW5 );
 }

//*************************************************************************************************
// Обработка прерывания TIMER5-CH3 - DMA2-Channel2, управление лентой светодиодов № 5
//*************************************************************************************************
void DMA2_Channel2_Event( uint32_t events ) {

    //сброс флагов прерывания выполняется в DMAx_Channelx_IRQHandler
    //передача буфера завершена выкл DMA2 - Channel2
    DMA_Cmd( DMA2_Channel2, DISABLE );
    //останов таймера
    TIM_Cmd( TIM5, DISABLE );
    osEventFlagsSet( rgb_event, EVN_RGB_SHOW6 );
 }

//*************************************************************************************************
// Обработка прерывания TIMER5-CH4 - DMA2-Channel1, управление лентой светодиодов № 6
//*************************************************************************************************
void DMA2_Channel1_Event( uint32_t events ) {

    //сброс флагов прерывания выполняется в DMAx_Channelx_IRQHandler
    //передача буфера завершена выкл DMA2 - Channel1
    DMA_Cmd( DMA2_Channel1, DISABLE );
    //останов таймера
    TIM_Cmd( TIM5, DISABLE );
    //osEventFlagsSet( rgb_event, EVN_RGB_END );
    EndTransfer();
 }

//*************************************************************************************************
// Функция выполняет запуск указанного PWM
//-------------------------------------------------------------------------------------------------
// PWMId pwm - ID PWM для запуска
//*************************************************************************************************
static void PWMStart( PWMId pwm ) {

    if ( pwm == DATA_PWM1 ) {
        //установка битов включения каналов
        SetBit( ws_exec, PWM_CHANEL_1 );
        //очищаем счетный регистр
        TIM_SetCounter( TIM2, 0 );
        //устанавливаем ШИМ-регистр таймера
        TIM_SetCompare1( TIM2, 0 );
        //установка размера буфера для передачи
        DMA_SetCurrDataCounter( DMA1_Channel5, SIZE_DMA_BUFF_BYTE );
        //запуск таймера TIMER2
        TIM_Cmd( TIM2, ENABLE );
        //запуск передачи
        DMA_Cmd( DMA1_Channel5, ENABLE );
       }
    if ( pwm == DATA_PWM2 ) {
        //установка битов включения каналов
        SetBit( ws_exec, PWM_CHANEL_2 );
        //очищаем счетный регистр
        TIM_SetCounter( TIM2, 0 );
        //устанавливаем ШИМ-регистр таймера
        TIM_SetCompare2( TIM2, 0 );
        //установка размера буфера для передачи
        DMA_SetCurrDataCounter( DMA1_Channel7, SIZE_DMA_BUFF_BYTE );
        //запуск таймера TIMER2
        TIM_Cmd( TIM2, ENABLE );
        //запуск передачи
        DMA_Cmd( DMA1_Channel7, ENABLE );
       }
    if ( pwm == DATA_PWM3 ) {
        SetBit( ws_exec, PWM_CHANEL_3 );
        //очищаем счетный регистр
        TIM_SetCounter( TIM5, 0 );
        //устанавливаем ШИМ-регистр таймера
        TIM_SetCompare1( TIM5, 0 );
        //установка размера буфера для передачи
        DMA_SetCurrDataCounter( DMA2_Channel5, SIZE_DMA_BUFF_BYTE );
        //запуск таймера TIMER2
        TIM_Cmd( TIM5, ENABLE );
        //запуск передачи
        DMA_Cmd( DMA2_Channel5, ENABLE );
       }
    if ( pwm == DATA_PWM4 ) {
        SetBit( ws_exec, PWM_CHANEL_4 );
        //очищаем счетный регистр
        TIM_SetCounter( TIM5, 0 );
        //устанавливаем ШИМ-регистр таймера
        TIM_SetCompare2( TIM5, 0 );
        //установка размера буфера для передачи
        DMA_SetCurrDataCounter( DMA2_Channel4, SIZE_DMA_BUFF_BYTE );
        //запуск таймера TIMER2
        TIM_Cmd( TIM5, ENABLE );
        //запуск передачи
        DMA_Cmd( DMA2_Channel4, ENABLE );
       }
    if ( pwm == DATA_PWM5 ) {
        SetBit( ws_exec, PWM_CHANEL_5 );
        //очищаем счетный регистр
        TIM_SetCounter( TIM5, 0 );
        //устанавливаем ШИМ-регистр таймера
        TIM_SetCompare3( TIM5, 0 );
        //установка размера буфера для передачи
        DMA_SetCurrDataCounter( DMA2_Channel2, SIZE_DMA_BUFF_BYTE );
        //запуск таймера TIMER2
        TIM_Cmd( TIM5, ENABLE );
        //запуск передачи
        DMA_Cmd( DMA2_Channel2, ENABLE );
       }
    if ( pwm == DATA_PWM6 ) {
        SetBit( ws_exec, PWM_CHANEL_6 );
        //очищаем счетный регистр
        TIM_SetCounter( TIM5, 0 );
        //устанавливаем ШИМ-регистр таймера
        TIM_SetCompare4( TIM5, 0 );
        //установка размера буфера для передачи
        DMA_SetCurrDataCounter( DMA2_Channel1, SIZE_DMA_BUFF_BYTE );
        //запуск таймера TIMER2
        TIM_Cmd( TIM5, ENABLE );
        //запуск передачи
        DMA_Cmd( DMA2_Channel1, ENABLE );
       }
 }

//*************************************************************************************************
// Функция формирует сообщение о завершении работы всех PWM
//*************************************************************************************************
static void EndTransfer( void ) {

    if ( ws_exec == PWM_CHANEL_ALL ) {
        //по всем каналам данные переданы
        ws_exec = 0x00;
        ws_update = false;
        osSemaphoreRelease( ws_busy );
        WS_PIN_CLR( PIN_CHK1 );
        WS_PIN_CLR( PIN_CHK2 );
        WS_PIN_CLR( PIN_CHK3 );
        osEventFlagsSet( audio_event, EVN_AUDIO_START );
       }
 }

//*************************************************************************************************
// Функция выполняет формирование данных для PWM и запускает вывод данных на массив лент
//-------------------------------------------------------------------------------------------------
// LED_RGB *rgb - указатель на буфер с кодами цветов RGB для всех лент
//*************************************************************************************************
static void WS2812Data( LRGB *rgb ) {

    uint16_t line, led;

    //проверка наличия блокировки вывода
    if ( ws_lock == true )
        osEventFlagsSet( audio_event, EVN_AUDIO_START );
    //формирование данных для PWM
    for ( line = 0; line < CFG_LINE_COUNT; line++ ) {
        for ( led = 0; led < CFG_LED_PER_LINE; led++, rgb++ )
            CreatePWMData( (PWM_GRB *)&dma_buffer[line][led], rgb );
       }
    WS_PIN_SET( PIN_CHK3 );
    //запуск вывода данных
    PWMStart( DATA_PWM1 );
 }

//*************************************************************************************************
// Функция формирует данные PWM для одного светодиода
//-------------------------------------------------------------------------------------------------
// PWM_GRB *pwm - указатель на буфер для размещения данных для PWM
// LED_RGB *rgb - указатель на буфер с кодами цветов
//*************************************************************************************************
static void CreatePWMData( PWM_GRB *pwm, LRGB *rgb ) {

    uint8_t i, r, g, b;
    
    if ( rgb == NULL )
        r = g = b = 0x00; //выключение светодиода
    else {
        r = rgb->red;
        g = rgb->green;
        b = rgb->blue;
       }
    for ( i = 0; i < CFG_BIT_PER_COLOR; i++ ) {
        pwm->green[i] = ( g & ( 1 << ( 7 - i ) ) ) ? WS2812B_1_VAL : WS2812B_0_VAL;
        pwm->red[i]   = ( r & ( 1 << ( 7 - i ) ) ) ? WS2812B_1_VAL : WS2812B_0_VAL;
        pwm->blue[i]  = ( b & ( 1 << ( 7 - i ) ) ) ? WS2812B_1_VAL : WS2812B_0_VAL;
       }
 }

//*************************************************************************************************
// Функция инициирует вывод данные на массив RGB лент
//-------------------------------------------------------------------------------------------------
// LED_RGB *rgb - указатель на буфер с кодами цветов RGB для всех лент
//                если rgb = NULL - все светодиоды выключаются
//*************************************************************************************************
void WS2812Show( LRGB *rgb ) {

    uint8_t i;
    
    WS_PIN_SET( PIN_CHK1 ); //начала цикла вывода
    if ( rgb != NULL && ( mode_ctrl == CNTRL_MODE_OFF || mode_ctrl == CNTRL_MODE_NOISE ) )
        return;
    if ( !osSemaphoreGetCount( ws_busy ) )
        WS_PIN_SET( PIN_CHK2 ); //состояние ожидания семафора
    //ждем пока все данные будут переданы
    osSemaphoreAcquire( ws_busy, osWaitForever );
    WS_PIN_CLR( PIN_CHK2 ); //ожидания семафора завершено
    if ( rgb == NULL )
        memset( (uint8_t *)&color_data, 0x00, sizeof( color_data ) ); //выкл всех линеек WS2812
    else {
        if ( memcmp( (uint8_t *)&color_data, (uint8_t *)rgb, sizeof( color_data ) ) != 0 )
            memcpy( (uint8_t *)&color_data, (uint8_t *)rgb, sizeof( color_data ) ); //вывод измененных данных
        else {
            WS_PIN_CLR( PIN_CHK1 );
            osSemaphoreRelease( ws_busy );
            return;
           }
       }
    //пересчет уровня яркости
    for ( i = 0; i < CFG_LED_TOTAL_CNT; i++ ) {
        color_data[i].red   = color_data[i].red * r_level / MAX_VALUE;
        color_data[i].green = color_data[i].green * g_level / MAX_VALUE;
        color_data[i].blue  = color_data[i].blue * b_level / MAX_VALUE;
       }
    WS_PIN_CLR( PIN_CHK1 ); //окончание цикла вывода
    //данные подготовлены
    ws_update = true;
 }

//*************************************************************************************************
// Функция установки общей яркости для всех лент
//-------------------------------------------------------------------------------------------------
// uint8_t level - уровень яркости 0 ... 255
//*************************************************************************************************
void WS2812Brightness( uint8_t level ) {

    r_level = level * MAX_LEVEL;
    g_level = level * MAX_LEVEL;
    b_level = level * MAX_LEVEL;
 }

//*************************************************************************************************
// Функция выполняет блокировку вывода данных на RGB ленты
//*************************************************************************************************
void WS2812Lock( void ) {

    ws_lock = true;
 }

//*************************************************************************************************
// Функция выполняет разблокировку вывода данных на RGB ленты
//*************************************************************************************************
void WS2812UnLock( void ) {

    ws_lock = false;
 }

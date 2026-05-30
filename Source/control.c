
//*************************************************************************************************
//
// Модуль управления режимами работы
//
//*************************************************************************************************

#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <stdbool.h>

#include "cmsis_os2.h"
#include "stm32f10x.h"

#include "led.h"
#include "audio.h"
#include "ir_nec.h"
#include "ports.h"
#include "parse.h"
#include "uart.h"
#include "events.h"
#include "color.h"
#include "color_def.h"
#include "ws2812.h"
#include "control.h"
#include "config.h"
#include "fft.h"
#include "message.h"
#include "param.h"
#include "vt100.h"
#include "font.h"

#include "check.h"

//*************************************************************************************************
// Внешние переменные
//*************************************************************************************************
extern CONFIG config;
extern uint16_t flash_status;
extern uint16_t right_level, left_level;

//*************************************************************************************************
// Переменные с внешним доступом
//*************************************************************************************************
osEventFlagsId_t ctrl_event = NULL, level_event = NULL;
ModeCntrl mode_ctrl = CNTRL_MODE_OFF;

//*************************************************************************************************
// Локальные константы
//*************************************************************************************************
#define DEBUG_KEY                  0        //вывод кодов пульта ДУ
#define DEBUG_CHART                0        //вывод значений амплитуд частот индикатора в консоль

#define TIME_SMILE_OPEN          800        //длительность с открытыми глазами (ms)
#define TIME_SMILE_CLOSE         200        //длительность с закрытыми глазами (ms)
#define TIME_SQUARE              200        //интервал анимации квадрата (ms)

#define TIME_DELAY_MODE         5000        //длительность оторажения текущего режима (ms)
#define TIME_DELAY_SOURCE       5000        //длительность отображения источника сигнала (ms)
#define TIME_NOISE_MEASURE       500        //длительность одного цикла измерения шума (ms)
#define TIME_DELAY_NOISE         300        //задержка перед началом и после завершения измерения уровня шума

#define TIME_INTERVAL_CHART      100        //интервал вывода амплитуд частот на индикатор (ms)

#define TIME_INTERVAL_MAX        100        //интервал вывода отладочных данных (ms)
#define TIME_INTERVAL_FFT        500        //интервал вывода амплитуд частот сигнала (ms)
#define TIME_INTERVAL_BAR        250        //интервал гистограммы (ms)

#define HISTOGRAM_LEN             33        //длинна гистрограммы в символах для вывода в консоль

//*************************************************************************************************
// Локальные переменные
//*************************************************************************************************
static uint8_t cnt_smile = 0;               //счет кол-ва показов смайлика включения
static bool smile_type = false;             //тип смайлика
static bool smile_open = false;             //тип отображения откр/закр глаза
static bool noise_next = false;             //признак завершения одного цикла измерения

static uint8_t chart[8] = { 0, };
static uint8_t smile_ok_opn[] = { 0x00, 0x66, 0x66, 0x00, 0x00, 0x81, 0x42, 0x3C };
static uint8_t smile_ok_cls[] = { 0x00, 0x00, 0x66, 0x00, 0x00, 0x81, 0x42, 0x3C };
static uint8_t smile_no_opn[] = { 0x00, 0x66, 0x66, 0x00, 0x00, 0x3C, 0x42, 0x81 };
static uint8_t smile_no_cls[] = { 0x00, 0x00, 0x66, 0x00, 0x00, 0x3C, 0x42, 0x81 };

static uint8_t source_line[]  = { 0x1C, 0x22, 0x09, 0x7D, 0x09, 0x22, 0x1C, 0x00 };
static uint8_t source_mic[]   = { 0x5C, 0x76, 0x63, 0x41, 0x63, 0x76, 0x5C, 0x00 };

static uint8_t bar_time[]     = { 0x00, 0x08, 0x08, 0x08, 0x08, 0x08, 0x08, 0x00 };

static uint8_t bar_out[8];
static uint8_t square_ind = 0;

static char buffer[120];

#ifdef FW_DEBUG
static ModeTest mode_test = TEST_OFF;
static uint16_t level, max1, max2;
static osTimerId_t tmr_test = NULL;
#endif

static osTimerId_t tmr_nom = NULL, tmr_end = NULL, tmr_sqr = NULL;
static osTimerId_t tmr_anim = NULL, tmr_chart = NULL;

//*************************************************************************************************
// Атрибуты объектов RTOS
//*************************************************************************************************
static const osThreadAttr_t task_attr1 = {
    .name = "Control", 
    .stack_size = 640,
    .priority = osPriorityNormal
 };

static const osThreadAttr_t task_attr2 = {
    .name = "Chart", 
    .stack_size = 696,
    .priority = osPriorityNormal
 };

static const osEventFlagsAttr_t evn_attr1 = { .name = "Control" };
static const osEventFlagsAttr_t evn_attr2 = { .name = "Level" };

static const osTimerAttr_t tmr_attr1 = { .name = "Smile" };
static const osTimerAttr_t tmr_attr2 = { .name = "Noise" };
static const osTimerAttr_t tmr_attr3 = { .name = "Chart" };
static const osTimerAttr_t tmr_attr4 = { .name = "Square" };
static const osTimerAttr_t tmr_attr5 = { .name = "Endmode" };

#ifdef FW_DEBUG
static const osTimerAttr_t tmr_attr6 = { .name = "TestCons" };
#endif

//*************************************************************************************************
// Прототипы локальных функций
//*************************************************************************************************
static void SmileShow( bool type );
static void SmileSwitch( void );
static void SmileOff( void );
static void TaskControl( void *argument );
static void TaskLevel( void *argument );

static void Timer1CallBack( void *arg );
static void Timer2CallBack( void *arg );
static void Timer3CallBack( void *arg );
static void Timer4CallBack( void *arg );
static void Timer5CallBack( void *arg );

#ifdef FW_DEBUG
static void Timer6CallBack( void *arg );
#endif

static void LevelChart( void );
static void Power( ModePower mode );
static void AudioSource( void );
static void ViewMode( void );
static void SquareSwitch( SquareAnimation mode );
static void NoiseMeasure( void );

#ifdef FW_DEBUG
static void TestCons( ModeTest type );
#endif

//*************************************************************************************************
// Инициализация
//*************************************************************************************************
void ControlInit( void ) {

    //очередь событий
    ctrl_event = osEventFlagsNew( &evn_attr1 );
    level_event = osEventFlagsNew( &evn_attr2 );
    //создаем задачу обработки команд
    osThreadNew( TaskControl, NULL, &task_attr1 );
    osThreadNew( TaskLevel, NULL, &task_attr2 );
    //инициализация таймеров
    tmr_anim = osTimerNew( Timer1CallBack, osTimerOnce, NULL, &tmr_attr1 );
    tmr_nom = osTimerNew( Timer2CallBack, osTimerOnce, NULL, &tmr_attr2 );
    tmr_chart = osTimerNew( Timer3CallBack, osTimerPeriodic, NULL, &tmr_attr3 );
    tmr_sqr = osTimerNew( Timer4CallBack, osTimerPeriodic, NULL, &tmr_attr4 );
    tmr_end = osTimerNew( Timer5CallBack, osTimerOnce, NULL, &tmr_attr5 );
    #ifdef FW_DEBUG
    tmr_test = osTimerNew( Timer6CallBack, osTimerOnce, NULL, &tmr_attr6 );
    #endif
 }

//*************************************************************************************************
// Задача обработки команд ДУ
//*************************************************************************************************
static void TaskControl( void *argument ) {

    uint8_t key;
    int32_t event;
    uint16_t error;
    #if DEBUG_KEY
    uint8_t rpt;
    #endif

    osTimerStart( tmr_sqr, TIME_SQUARE );
    for ( ;; ) {
        event = osEventFlagsWait( ctrl_event, EVN_CNTRL_MASK, osFlagsWaitAny, osWaitForever );
        if ( event < 0 )
            continue;
        //выкл уст-ва
        if ( event == EVN_CNTRL_OFF )
            Power( POWER_OFF );
        //отображение состояние контроллера
        if ( event == EVN_CNTRL_READY || event == EVN_CNTRL_MODE )
            ViewMode();
        //сохранение параметров
        if ( event == EVN_CNTRL_SAVE ) {
            osThreadSuspend( adc_task );
            osThreadSuspend( rgb_task );
            error = ConfigSave( SAVE_DATA );
            sprintf( buffer, Message( CONS_MSG_SAVE_PARAM ), FlashDescErr( error ) );
            UartSendStr( buffer );
            osThreadResume( adc_task );
            osThreadResume( rgb_task );
            if ( error == FLASH_COMPLETE )
                osEventFlagsSet( beep_event, EVN_BEEP_SHORT2 );
            else osEventFlagsSet( beep_event, EVN_BEEP_LONG1 );
           }
        //запуск режима измерения уровня шумов
        if ( event == EVN_CNTRL_NOISE ) {
            SetMode( CNTRL_MODE_NOISE );
            NoiseMeasure();
           }
        //установка параметров по умолчанию
        if ( event == EVN_CNTRL_PARAM ) {
            ParamDefault();
            UartSendStr( Message( CONS_MSG_PARAM_DEF ) );
            osEventFlagsSet( beep_event, EVN_BEEP_SHORT2 );
           }
        //обработка команд от ДУ
        if ( event & EVN_CNTRL_EXEC ) {
            key = event & EVN_CNTRL_MASK_KEY & EVN_CNTRL_MASK_DATA;
            #if DEBUG_KEY == 1
            rpt = ( event & EVN_CNTRL_MASK_RPT & EVN_CNTRL_MASK_DATA ) >> 8;
            sprintf( buffer, "MODE = %u  KEY = 0x%02X RPT = %u\r\n", mode_ctrl, key, rpt );
            UartSendStr( buffer );
            #endif
            //вкл уст-ва
            if ( key == KEY_STAR && mode_ctrl == CNTRL_MODE_OFF ) {
                Power( POWER_ON );
                continue;
               }
            //переключение источника сигнала
            if ( key == KEY_STAR ) {
                AudioSource();
                osEventFlagsSet( beep_event, EVN_BEEP_SHORT );
                continue;
               }
            //изменение режима работы
            if ( mode_ctrl != CNTRL_MODE_OFF ) {
                if ( ColorMode( key ) ) { 
                    SetMode( CNTRL_MODE_VIEW );
                    ViewMode();
                    osEventFlagsSet( beep_event, EVN_BEEP_SHORT );
                   }
               }
            //вывод текущего режима при нажатии клавиши "ОК" пульта ДУ
            if ( key == KEY_OK && ( mode_ctrl == CNTRL_MODE_SQUARE || mode_ctrl == CNTRL_MODE_CHART ) ) {
                SetMode( CNTRL_MODE_VIEW );
                ViewMode();
                osEventFlagsSet( beep_event, EVN_BEEP_SHORT );
                continue;
               }
            //завершение вывода текущего режима при нажатии клавиши "ОК" пульта ДУ
            if ( key == KEY_OK && mode_ctrl != CNTRL_MODE_OFF ) {
                SmileOff();
                osTimerStop( tmr_end );
                SetMode( CNTRL_MODE_SQUARE );
                osEventFlagsSet( beep_event, EVN_BEEP_SHORT );
               }
           }
       }
 }

//*************************************************************************************************
// Задача управления выводом уровней сигналов
//*************************************************************************************************
static void TaskLevel( void *argument ) {

    int32_t event;
    
    osTimerStart( tmr_chart, TIME_INTERVAL_CHART );
    for ( ;; ) {
        event = osEventFlagsWait( level_event, EVN_LEVEL_MASK, osFlagsWaitAny, osWaitForever );
        if ( event < 0 )
            continue;
        if ( event & EVN_LEVEL_CHART && mode_ctrl == CNTRL_MODE_CHART )
            LevelChart();
        
        #ifdef FW_DEBUG
        if ( event & EVN_TEST_START ) {
            level = max1 = max2 = 0;
            mode_test = (ModeTest)( event & 0x0000000F );
            osEventFlagsClear( level_event, 0x0000000F );
            VT100ClearScreen();
            TestCons( mode_test );
           }
        if ( event & EVN_TEST_RUN )
            TestCons( mode_test );
        if ( event & EVN_TEST_STOP ) {
            mode_test = TEST_OFF;
            osTimerStop( tmr_test );
           }
        #endif
       }
 }

//*************************************************************************************************
// Функция обратного вызова таймера - анимация смайликов
//*************************************************************************************************
static void Timer1CallBack( void *arg ) {

    SmileSwitch();
 }

//*************************************************************************************************
// Функция обратного вызова таймера - смена цикла измерения уровня шума
//*************************************************************************************************
static void Timer2CallBack( void *arg ) {

    noise_next = false;
 }

//*************************************************************************************************
// Функция обратного вызова таймера - вывод амплитуд частот на индикатор
//*************************************************************************************************
static void Timer3CallBack( void *arg ) {

    osEventFlagsSet( level_event, EVN_LEVEL_CHART );
 }

//*************************************************************************************************
// Функция обратного вызова таймера - анимация квадрата
//*************************************************************************************************
static void Timer4CallBack( void *arg ) {

    SquareSwitch( SQR_ANIMATION_NEXT );
 }

//*************************************************************************************************
// Функция обратного вызова таймера - завершение отображения текущего режима/источника аудиосигнала
//*************************************************************************************************
static void Timer5CallBack( void *arg ) {

    //выведем информацию о текущем режиме работы
    SetMode( CNTRL_MODE_CHART );
 }

//*************************************************************************************************
// Функция обратного вызова таймера - вывод отладочных данных в консоль
//*************************************************************************************************
#ifdef FW_DEBUG
static void Timer6CallBack( void *arg ) {

    osEventFlagsSet( level_event, EVN_TEST_RUN );
 }
#endif

//*************************************************************************************************
// Функция вкл/выкл уст-ва
//-------------------------------------------------------------------------------------------------
// ModePower mode - режим
//*************************************************************************************************
static void Power( ModePower mode ) {

    if ( mode == POWER_OFF ) {
        SetMode( CNTRL_MODE_OFF );
        WS2812Show( NULL );
        osTimerStop( tmr_end );
        SquareSwitch( SQR_ANIMATION_OFF );
        SmileShow( false );
        osEventFlagsSet( beep_event, EVN_BEEP_LONG1 );
       }
    if ( mode == POWER_ON ) {
        cnt_smile = 6;
        SetMode( CNTRL_MODE_ON );
        WS2812Show( NULL );
        SmileShow( true );
        if ( flash_status & ERR_DEFAULT )
            osEventFlagsSet( beep_event, EVN_BEEP_SHORT3 );
        else osEventFlagsSet( beep_event, EVN_BEEP_LONG );
        flash_status = 0;
       }
    
 }

//*************************************************************************************************
// Функция отображения на индикаторе текущего режима работы
//*************************************************************************************************
static void ViewMode( void ) {

    if ( mode_ctrl == CNTRL_MODE_OFF ) {
        WS2812Show( NULL );
        SmileShow( false );
       }
    if ( mode_ctrl == CNTRL_MODE_ON ) {
        WS2812Show( NULL );
        cnt_smile = 6;
        SmileShow( true );
       }
    if ( mode_ctrl == CNTRL_MODE_VIEW ) {
        //отображение текущего режима
        if ( config.current_mode == MODE_STROBOSCOPE3 || config.current_mode == MODE_RUNNING_FREQ || config.current_mode == MODE_STROBOSCOPE1 )
            LedChar( config.current_mode, config.freq_mode, MODE_DIGIT2 );
        else if ( config.current_mode == MODE_COLOR_LIGHTING )
            LedChar( config.current_mode, config.light_mode, MODE_DIGIT3 );
        else LedChar( config.current_mode, 0, MODE_DIGIT1 );
        //запуск таймера ожидания выбора режима 
        osTimerStart( tmr_end, TIME_DELAY_MODE );
       }
    if ( mode_ctrl == CNTRL_MODE_SQUARE ) {
        SquareSwitch( SQR_ANIMATION_ON );
       }
 }

//*************************************************************************************************
// Функция переключения источник аудиосигнала: линейный вход - микрофон
// При первом вызове отображается текущий источник аудиосигнала
//*************************************************************************************************
static void AudioSource( void ) {

    if ( mode_ctrl == CNTRL_MODE_VIEW || mode_ctrl == CNTRL_MODE_SQUARE || mode_ctrl == CNTRL_MODE_CHART ) {
        //вывод значения текущего источника аудиосигнала
        SetMode( CNTRL_MODE_SOURCE );
        if ( config.type_source == SOURCE_IN )
           LedData( source_line );
        if ( config.type_source == SOURCE_MIC )
           LedData( source_mic );
        osTimerStart( tmr_end, TIME_DELAY_SOURCE );
        return;
       }
    if ( mode_ctrl == CNTRL_MODE_SOURCE ) {
        //переключение источника сигнала
        osTimerStart( tmr_end, TIME_DELAY_SOURCE );
        if ( config.type_source == SOURCE_IN ) {
            config.type_source = SOURCE_MIC;
            LedData( source_mic );
            UartSendStr( Message( CONS_MSG_LINE_MIC ) );
           }
        else {
            config.type_source = SOURCE_IN;
            LedData( source_line );
            UartSendStr( Message( CONS_MSG_LINE_IN ) );
           }
       }
 }

//*************************************************************************************************
// Функция вкл отображения смайликов
//-------------------------------------------------------------------------------------------------
// bool type - тип отображаемого смайлика :) :(
//             true  - :)
//             false - :(
//*************************************************************************************************
static void SmileShow( bool type ) {

    smile_type = type;
    //включение смайлика
    if ( smile_type )
        LedData( smile_ok_opn );
    else LedData( smile_no_opn );
    //запуск таймера анимации смайлика
    osTimerStart( tmr_anim, TIME_SMILE_OPEN );
 }

//*************************************************************************************************
// Функция анимации смайликов, вызывается из таймера
//*************************************************************************************************
static void SmileSwitch( void ) {

    if ( smile_open ) {
        //с окрытыми глазами
        if ( smile_type )
            LedData( smile_ok_opn );
        else LedData( smile_no_opn );
        osTimerStart( tmr_anim, TIME_SMILE_OPEN );
       }
    else {
        //с закрытыми глазами
        if ( smile_type )
            LedData( smile_ok_cls );
        else LedData( smile_no_cls );
        osTimerStart( tmr_anim, TIME_SMILE_CLOSE );
       }
    smile_open = !smile_open;
    //проверка на выключения смайлика по завершению заданного кол-ва отображений
    if ( cnt_smile && smile_type == true ) {
        cnt_smile--;
        if ( !cnt_smile ) {
            SmileOff();
            SetMode( CNTRL_MODE_VIEW );
           }
       }
 }

//*************************************************************************************************
// Функция выключения смайликов
//*************************************************************************************************
static void SmileOff( void ) {

    cnt_smile = 0;
    osTimerStop( tmr_anim );
    //выключение смайлика
    LedData( NULL );
 }

//*************************************************************************************************
// Функция анимации квадрата, анимация выполняется при square_ind > 0
//-------------------------------------------------------------------------------------------------
// SquareAnimation mode - режим работы: вкл/выкл/анимация
//*************************************************************************************************
static void SquareSwitch( SquareAnimation mode ) {

    if ( mode == SQR_ANIMATION_ON && !square_ind )
        square_ind = 1; //запуск анимации
    if ( mode == SQR_ANIMATION_OFF ) {
        square_ind = 0; //выкл анимации
        LedData( NULL );
        return;
       }
    if ( mode_ctrl != CNTRL_MODE_SQUARE )
        return;
    if ( mode == SQR_ANIMATION_NEXT && square_ind ) {
        LedData( (uint8_t *)&square[square_ind - 1] );
        if ( ++square_ind > SIZE_ARRAY( square ) )
            square_ind = 1;
       }
 }

//*************************************************************************************************
// Функция установки режима контроллера
//-------------------------------------------------------------------------------------------------
// ModeCntrl mode - устанавливаемый режим
//*************************************************************************************************
static void SetMode( ModeCntrl mode ) {

    mode_ctrl = mode;
    if ( mode == CNTRL_MODE_CHART )
        mode_ctrl = CNTRL_MODE_CHART;
    if ( mode == CNTRL_MODE_SQUARE ) {
        square_ind = 0;
        mode_ctrl = CNTRL_MODE_SQUARE;
       }
    SmileOff();
    LedData( NULL );
    osEventFlagsSet( ctrl_event, EVN_CNTRL_MODE );
 }

//*************************************************************************************************
// Функция переключения: анимации квадрата <-> анализатор спектра при наличии/отсутствии аудиосигнала
//-------------------------------------------------------------------------------------------------
// AudioSignal mode - признак наличия/отсутствия аудиосигнала
//*************************************************************************************************
void Audio( AudioSignal mode ) {

    if ( mode == AUDIO_OFF && mode_ctrl == CNTRL_MODE_CHART )
        SetMode( CNTRL_MODE_SQUARE );
    if ( mode == AUDIO_ON && mode_ctrl == CNTRL_MODE_SQUARE )
        SetMode( CNTRL_MODE_CHART );
 }

//*************************************************************************************************
// Функция измерения уровня шума
//*************************************************************************************************
static void NoiseMeasure( void ) {

    uint8_t cnt, i;
    uint16_t max_lvl, max_lvl_tot = 0, level1, level2;
    uint16_t max_frq, max_frq_tot = 0, size, *ptr;

    WS2812Show( NULL );
    WS2812Lock();
    LedData( NULL );
    UartSendStr( Message( CONS_MSG_NOISE_MEASURE ) );
    osEventFlagsSet( beep_event, EVN_BEEP_SHORT );
    osDelay( TIME_DELAY_NOISE );
    //запуск режима определения уровня шумов
    memcpy( bar_out, bar_time, sizeof( bar_out ) );
    for ( cnt = 16; cnt && mode_ctrl != CNTRL_MODE_OFF; cnt-- ) {
        max_frq = max_lvl = 0;
        //вывод индикации отсчета времени продолжительности измерения
        LedBarChart( bar_out );
        if ( cnt & 0x01 ) {
            bar_out[1]--;
            bar_out[3] = bar_out[2] = bar_out[1];
           }
        else {
            bar_out[4]--;
            bar_out[6] = bar_out[5] = bar_out[4];
           }
        osDelay( 10 );
        noise_next = true;
        osTimerStart( tmr_nom, TIME_NOISE_MEASURE );
        do {
            //выполняем чтение уровня сиганала 1 сек
            level1 = GetAudio( config.type_source, AUDIO_RIGHT );
            level2 = GetAudio( config.type_source, AUDIO_LEFT );
            //ищем максимумы для одного измерения
            if ( level1 > max_lvl )
                max_lvl = level1;
            if ( level2 > max_lvl )
                max_lvl = level2;
            //ищем максимум всех измерений
            if ( level1 > max_lvl_tot )
                max_lvl_tot = level1;
            if ( level2 > max_lvl_tot )
                max_lvl_tot = level2;
            osDelay( 10 );
            //выполняем измерения уровня спектра в течении 1 сек
            ptr = GetADCData( DATA_FREQUECY, &size );
            for ( i = 0; i < size; i++, ptr++ ) {
                //ищем максимумы для одного измерения
                if ( *ptr > max_frq )
                    max_frq = *ptr;
                //ищем максимум всех измерений
                if ( *ptr > max_frq_tot )
                    max_frq_tot = *ptr;
               }
           } while ( noise_next );
        sprintf( buffer, "%02u: LVL = %5u FRQ = %5u\r\n", cnt - 1, max_lvl, max_frq );
        UartSendStr( buffer );
       }
    osDelay( 500 );
    LedBarChart( NULL );
    //нижний порог как максимум тишины
    if ( config.type_source == SOURCE_MIC ) {
        config.low_mic_level = max_lvl_tot + CFG_PASS_LEVEL_ADD;
        config.low_mic_spektr = max_frq_tot + CFG_PASS_FREQ_ADD;
       }
    else config.low_linein_spektr = max_frq_tot + CFG_PASS_FREQ_ADD;
    if ( config.type_source == SOURCE_MIC )
        sprintf( buffer, "--- LVL = %5u/%5u FRQ = %5u/%5u\r\n", max_lvl_tot, config.low_mic_level, max_frq_tot, config.low_mic_spektr );
    else sprintf( buffer, "--- LVL = %5u/%5u FRQ = %5u\r\n", max_lvl_tot, max_frq_tot, config.low_linein_spektr );
    UartSendStr( buffer );
    osEventFlagsSet( beep_event, EVN_BEEP_SHORT3 );
    osDelay( TIME_DELAY_NOISE );
    WS2812UnLock();
    SetMode( CNTRL_MODE_CHART );
 }

//*************************************************************************************************
// Функция вывода амплитуд частот на индикатор
//*************************************************************************************************
static void LevelChart( void ) {

    uint8_t i, grp;
    uint16_t *ptr, size, sum, bar;
    
    //получение данных БПФ
    ptr = FFTData( &size );
    if ( ptr == NULL )
        return;

    #if DEBUG_CHART == 1 && defined( FW_DEBUG )
    VT100ClearScreen();
    VT100SetCursorPos( 1, 1 );
    #endif
    for ( grp = 0; grp < 8; grp++ ) {
        for ( sum = 0, i = 0; i < 4; i++, ptr++ )
            sum += *ptr;
        bar = MapInt( sum/4, 0, 30, 0, 8 );
        if ( bar )
            chart[grp] = bar;
        else chart[grp] = 1;
        #if DEBUG_CHART == 1 && defined( FW_DEBUG )
        sprintf( buffer, "%u - %3u\r\n", grp, sum/4 );
        UartSendStr( buffer );
        #endif
       }
    LedBarChart( chart );
 }

#ifdef FW_DEBUG

//*************************************************************************************************
// Функция вывода отладочных данных в консоль
//-------------------------------------------------------------------------------------------------
// ModeLevel type - тип вывода отладочной информации
//*************************************************************************************************
static void TestCons( ModeTest type ) {

    char *str;
    uint16_t i, max, s1, size, *ptr, add;
    float ind_frq;

    if ( type == TEST_VOL ) {
        //вывод уровня входных сигналов в виде горизонтальной гистограммы
        VT100SetCursorPos( 1, 1 );
        //левый канал
        str = buffer;
        memset( buffer, 0x00, sizeof( buffer ) );
        str += sprintf( str, "LEFT  %3u | ", left_level );
        add = MapInt( left_level, 0, MAX_LEVEL, 0, HISTOGRAM_LEN );
        memset( str, '*', add );
        str += add;
        memset( str, ' ', HISTOGRAM_LEN - add );
        str += HISTOGRAM_LEN - add;
        str += sprintf( str, "\r\n" );
        UartSendStr( buffer );
        //правый канал
        str = buffer;
        memset( buffer, 0x00, sizeof( buffer ) );
        str += sprintf( str, "RIGHT %3u | ", right_level );
        add = MapInt( right_level, 0, MAX_LEVEL, 0, HISTOGRAM_LEN );
        memset( str, '*', add );
        str += add;
        memset( str, ' ', HISTOGRAM_LEN - add );
        str += HISTOGRAM_LEN - add;
        str += sprintf( str, "\r\n" );
        UartSendStr( buffer );
        //максималное значение
        str = buffer;
        UartSendStr( Message( CONS_MSG_DELIM ) );
        if ( left_level > max1 )
            max1 = left_level;
        if ( right_level > max1 )
            max1 = right_level;
        str += sprintf( str, "MAX =  %3u\r\n", max1 );
        UartSendStr( buffer );
        UartSendStr( Message( CONS_MSG_DELIM ) );
        //запуск таймера интервала вывода
        osTimerStart( tmr_test, TIME_INTERVAL_BAR );
       }

    if ( type == TEST_MAX ) {
        //вывод максимумов уровней амплитуд сигналов
        level = GetAudio( SOURCE_IN, AUDIO_LEFT );
        if ( level > max1 )
            max1 = level;
        //уровень максимальной амплитуды частот
        ptr = GetADCData( DATA_FREQUECY, &size );
        for ( max2 = 0, i = 0; i < size; i++, ptr++ ) {
            if ( *ptr > max2 )
                max2 = *ptr;
           }
        sprintf( buffer, "LVL = %3u/MAX: %3u - FFT MAX = %4u\r\n", level, max1, max2 );
        UartSendStr( buffer );
        //запуск таймера интервала вывода
        osTimerStart( tmr_test, TIME_INTERVAL_MAX );
       }

    if ( type == TEST_FFT ) {
        //вывод уровней амплитуд исходных сигналов для БПФ
        UartSendStr( "\r\n\r\n" );
        UartSendStr( "ADC16 - IIR\r\n-----------------\r\n" );
        ptr = GetADCData( DATA_SAMPLE, &s1 );
        for ( max1 = 0, i = 0; i < s1; i++, ptr++ ) {
            if ( *ptr > max1 )
                max1 = *ptr;
            sprintf( buffer, "%5u\r\n", *ptr );
            UartSendStr( buffer );
           }
        sprintf( buffer, "MAX = %5u\r\n", max1 );
        UartSendStr( buffer );
        //вывод уровней амплитуд БПФ
        UartSendStr( "\r\n\r\n" );
        UartSendStr( "FRQ 16\r\n-----------------\r\n" );
        ptr = GetADCData( DATA_FREQUECY, &s1 );
        for ( max1 = 0, i = 0; i < s1; i++, ptr++ ) {
            if ( *ptr > max1 )
                max1 = *ptr;
            sprintf( buffer, "%5u\r\n", *ptr );
            UartSendStr( buffer );
           }
        sprintf( buffer, "MAX = %5u\r\n", max1 );
        UartSendStr( buffer );
        UartSendStr( Message( CONS_MSG_DELIM ) );
        //запуск таймера интервала вывода
        osTimerStart( tmr_test, TIME_INTERVAL_FFT );
       }

    if ( type == TEST_CHART ) {
        //получение данных БПФ после обработки (фильтрации)
        ptr = FFTData( &size );
        if ( ptr == NULL )
            return;
        //очистка экрана консоли
        VT100SetCursorPos( 1, 1 );
        //вывод горизонтальной гистограммы АЧХ
        for ( i = 0, max1 = 0; i < size; i++, ptr++ ) {
            str = buffer;
            memset( buffer, 0x00, sizeof( buffer ) );
            if ( *ptr > max )
                max = *ptr;
            //вывод: частота/значение БПФ
            ind_frq = i * ( (float)16 / (float)FFT_CNT_SAMPLES );
            str += sprintf( str, "%2u %2.2f: %3u | ", i + 1, ind_frq, *ptr );
            add = MapInt( *ptr, 0, 100, 0, HISTOGRAM_LEN );
            memset( str, '*', add );
            str += add;
            memset( str, ' ', HISTOGRAM_LEN - add );
            str += HISTOGRAM_LEN - add;
            str += sprintf( str, "\r\n" );
            UartSendStr( buffer );
           }
        str += sprintf( str, "MAX =   %4u\r\n", max );
        UartSendStr( buffer );
        UartSendStr( Message( CONS_MSG_DELIM ) );
        //запуск таймера интервала вывода
        osTimerStart( tmr_test, TIME_INTERVAL_BAR );
       }
 }

#endif

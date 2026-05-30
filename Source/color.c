
//*************************************************************************************************
//
// Основной модуль управления цветомузыкой
//
//*************************************************************************************************

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdio.h>

#include "cmsis_os2.h"
#include "stm32f10x.h"
#include "gpio_stm32f10x.h"

#include "main.h"
#include "audio.h"
#include "ports.h"
#include "parse.h"
#include "config.h"
#include "led.h"
#include "color.h"
#include "color_def.h"
#include "control.h"
#include "param.h"
#include "events.h"
#include "ir_nec.h"
#include "math.h"
#include "fft.h"
#include "ws2812.h"
#include "uart.h"
#include "vt100.h"

//*************************************************************************************************
// Внешние переменные
//*************************************************************************************************
extern CONFIG config;
extern ModeCntrl mode_ctrl;

//*************************************************************************************************
// Переменные с внешним доступом
//*************************************************************************************************
uint16_t left_level, right_level;           //левый, правый канал уровень сигнала после фильтра БИХ

osThreadId_t task_control = NULL;
osEventFlagsId_t strobe_event = NULL;

//*************************************************************************************************
// Локальные константы
//*************************************************************************************************
#define DEBUG_THRESHOLD         0           //включить вывод отладочной информации для контроля
                                            //превышении порогов аудиосигнала

#define DEBUG_SMOOTH_BRIGHT     0           //включить вывод отладочной информации для
                                            //контроля понижения яркости

#define TIME_AUDIO_PAUSE        2500        //длительность отсутствия аудио сигнала 
                                            //для включения анимации квадрата msec

//RGB палитра радуга
static const CRGBPalette16 rainbow_colors = {
    { 0xFF, 0x00, 0x00 },                   //красный
    { 0xD5, 0x2A, 0x00 },                   //оранжевый
    { 0xAB, 0x55, 0x00 },                   //желтый
    { 0xAB, 0x7F, 0x00 },                   //светло-желтый
    { 0xAB, 0xAB, 0x00 },                   //золотой
    { 0x56, 0xD5, 0x00 },                   //зеленый
    { 0x00, 0xFF, 0x00 },                   //ярко-зеленый
    { 0x00, 0xD5, 0x2A },                   //светло-зеленый
    { 0x00, 0xAB, 0x55 },                   //темно-зеленый
    { 0x00, 0x56, 0xAA },                   //синий-зеленый
    { 0x00, 0x00, 0xFF },                   //синий
    { 0x2A, 0x00, 0xD5 },                   //фиолетовый
    { 0x55, 0x00, 0xAB },                   //темно-фиолетовый
    { 0x7F, 0x00, 0x81 },                   //пурпурный
    { 0xAB, 0x00, 0x55 },                   //розовый
    { 0xD5, 0x00, 0x2B }                    //красновато-розовый
 };

//RGB градиент-палитра от зелёного к красному для индикации уровня сигнала
static const CRGBPalette16 level_colors = {
    { 0x56, 0xD5, 0x00 },                   //зеленый
    { 0x56, 0xD5, 0x00 },                   //зеленый
    { 0x56, 0xD5, 0x00 },                   //зеленый
    { 0x56, 0xD5, 0x00 },                   //зеленый
    { 0x56, 0xD5, 0x00 },                   //зеленый
    { 0x56, 0xD5, 0x00 },                   //зеленый
    { 0x56, 0xD5, 0x00 },                   //зеленый
    { 0xAB, 0x55, 0x00 },                   //желтый
    { 0xAB, 0x55, 0x00 },                   //желтый
    { 0xAB, 0x55, 0x00 },                   //желтый
    { 0xE5, 0x51, 0x37 },                   //оранжевый
    { 0xE5, 0x51, 0x37 },                   //оранжевый
    { 0xE5, 0x51, 0x37 },                   //оранжевый
    { 0xFF, 0x00, 0x00 },                   //красный
    { 0xFF, 0x00, 0x00 },                   //красный
    { 0xFF, 0x00, 0x00 }                    //красный
 };

//RGB градиент-палитра для индикации уровня сигнала в разрезе частот
static const CRGBPalette16 speckr_colors = {
    { 0xFF, 0x00, 0x00 },                   //красный
    { 0xFF, 0x00, 0x00 },                   //красный
    { 0xFF, 0x00, 0x00 },                   //красный
    { 0xD5, 0x2A, 0x00 },                   //оранжевый
    { 0xD5, 0x2A, 0x00 },                   //оранжевый
    { 0x56, 0xD5, 0x00 },                   //зеленый
    { 0x56, 0xD5, 0x00 },                   //зеленый
    { 0x56, 0xD5, 0x00 },                   //зеленый
    { 0x00, 0xFF, 0x00 },                   //ярко-зеленый
    { 0x00, 0xFF, 0x00 },                   //ярко-зеленый
    { 0x00, 0xFF, 0x00 },                   //ярко-зеленый
    { 0x00, 0x00, 0xFF },                   //синий
    { 0x00, 0x00, 0xFF },                   //синий
    { 0x00, 0x00, 0xFF },                   //синий
    { 0x00, 0x00, 0xFF },                   //синий
    { 0x00, 0x00, 0xFF }                    //синий
 };

//*************************************************************************************************
// Локальные переменные
//*************************************************************************************************
//                                      ПРОВЕРЕННЫЕ
//*************************************************************************************************
static bool audio_signal = false;               //признак наличия аудиосигнала

static uint32_t time_cycle = TIME_CYCLE_VU;
static CRGB color_led[CFG_LED_TOTAL_CNT];       //массив данных для светодиодов
static int16_t strobe_bright = 0;               //яркость при стробировании
static bool strobe_busy = false;
static int16_t bright_freq[3];                  //уровни яркости в разрезе частот

static uint8_t shift_color = 0;                 //индекс смещения цветов для режима "цветомузыка" (чередование частотот 3х3 сегмента)
static uint8_t shift_cnt = 0;                   //задержка смещения цветов

static int16_t this_color, rainbow_steps;       //управление цветом режима "цветная подсветка"
static uint8_t hue = 0;                         //цвет при смене шага

static float left_level_iir, right_level_iir;   //левый,правый канал уровень сигнала фильтра БИХ
static uint8_t left_lenght = 0;                 //левый канал уровень сигнала -> длина ленты
static uint8_t right_lenght = 0;                //правый канал уровень сигнала -> длина ленты

static float freq_data_avg[FFT_RES_SAMPLES];    //данные БПФ для БИХ фильтрации
static float freq_data_flt[FFT_RES_SAMPLES];    //данные БПФ для БИХ фильтрации
static uint16_t freq_data[FFT_RES_SAMPLES];     //данные БПФ с нормированием

static bool running_flag[3];                    //признак изменения яркости в разрезе частот для режима "бегущей частоты"
static bool color_music_flash[3];               //признак срабатывания порога в разрезе частот для режима "стробоскоп"

static uint16_t level_band[3];                  //максимумы уровней по низким/средним/высоким частотам
static uint16_t level_band_prev[3];             //максимумы уровней по низким/средним/высоким частотам предыдущее значение
static float level_band_avg[3] = { 40, 16, 10 };//максимумы уровней по низким/средним/высоким частотам
                                                //после фильтра БИХ с постоянным коэффициентом

static uint8_t rainbow_loop = 0;                //счетчик кол-во периодов MAIN_LOOP для смены шага
                                                //цвета радуги в режиме "шкала громкости" (радуга)

static osMessageQueueId_t run_que = NULL;
static osTimerId_t tmr_up = NULL, tmr_dn = NULL, tmr_sqr = NULL;

#if ( DEBUG_THRESHOLD == 1 || DEBUG_SMOOTH_BRIGHT == 1 ) && defined( FW_DEBUG ) 
static char buffer[40];
#endif

//*************************************************************************************************
// Атрибуты объектов RTOS
//*************************************************************************************************
static const osThreadAttr_t task1_attr = {
    .name = "Color", 
    .stack_size = 768,
    .priority = osPriorityNormal
 };

static const osThreadAttr_t task2_attr = {
    .name = "Strobe", 
    .stack_size = 256,
    .priority = osPriorityNormal
 };

static const osThreadAttr_t task3_attr = {
    .name = "Lighting",
    .stack_size = 256,
    .priority = osPriorityNormal
 };

static const osThreadAttr_t task4_attr = {
    .name = "Level",
    .stack_size = 256,
    .priority = osPriorityNormal
 };

static const osThreadAttr_t task5_attr = {
    .name = "Runnig",
    .stack_size = 256,
    .priority = osPriorityNormal
 };

static const osEventFlagsAttr_t evn_attr1 = { .name = "Strobe" };
static const osMessageQueueAttr_t que_attr = { .name = "Ruuning" };

static const osTimerAttr_t tmr_attr1 = { .name = "StrobeUp" };
static const osTimerAttr_t tmr_attr2 = { .name = "StrobeDn" };
static const osTimerAttr_t tmr_attr3 = { .name = "SquareOn" };

//*************************************************************************************************
// Прототипы локальных функций
//*************************************************************************************************
static void MainColor( void );
static void TaskColor( void *argument );
static void TaskStrobe( void *argument );
static void TaskLighting( void *argument );
static void TaskLevel( void *argument );
static void TaskRunning( void *argument );

static void Timer1CallBack( void *arg );
static void Timer2CallBack( void *arg );
static void Timer3CallBack( void *arg );

static void Animation( void );
static void HighFreq( void );
static void MedFreq( void );
static void LowFreq( void );
static void Silence( void );
static void ModeRunning( void );
static void SetColor( uint8_t index, CRGB crgb );

static uint16_t *FFTDataCalc( uint16_t *size );
static int16_t ConstrainInt( int16_t value, int16_t min, int16_t max );
static CRGB ColorFromPalette( CRGBPalette16 *pal, uint8_t index, uint8_t brightness, TBlendType blendType );
static CRGB HSVtoRGB( uint16_t huesrc, uint8_t sat, uint8_t bright );
static uint8_t Scale8( uint8_t i, uint8_t scale );

//*************************************************************************************************
// Инициализация таймера, прерывания и задачи управления
//*************************************************************************************************
void ColorInit( void ) {

    //очередь полученных сообщений
    run_que = osMessageQueueNew( 32, sizeof( CRGB ), &que_attr );
    //очередь событий
    strobe_event = osEventFlagsNew( &evn_attr1 );
    //создаем задачи обработки
    task_control = osThreadNew( TaskColor, NULL, &task1_attr );
    osThreadNew( TaskStrobe, NULL, &task2_attr );
    osThreadNew( TaskLighting, NULL, &task3_attr );
    osThreadNew( TaskLevel, NULL, &task4_attr );
    osThreadNew( TaskRunning, NULL, &task5_attr );
    //инициализация таймеров
    tmr_up = osTimerNew( Timer1CallBack, osTimerPeriodic, NULL, &tmr_attr1 );
    tmr_dn = osTimerNew( Timer2CallBack, osTimerPeriodic, NULL, &tmr_attr2 );
    tmr_sqr = osTimerNew( Timer3CallBack, osTimerOnce, NULL, &tmr_attr3 );
 }

//*************************************************************************************************
// Задача управления основным алгоритмом
//*************************************************************************************************
static void TaskColor( void *argument ) {

    for ( ;; ) {
        MainColor();
        WdtReload();
        osDelay( time_cycle );
       }
 }

//*************************************************************************************************
// Задача управления режимом "стробоскоп"
//*************************************************************************************************
static void TaskStrobe( void *argument ) {

    int32_t event;

    for ( ;; ) {
        event = osEventFlagsWait( strobe_event, EVN_COLOR_STROBE, osFlagsWaitAny, osWaitForever );
        //пропускаем т.к. не наш режим
        if ( config.current_mode != MODE_STROBOSCOPE1 || mode_ctrl == CNTRL_MODE_OFF )
            continue;
        //событие запуска стробоскопа
        if ( event & EVN_COLOR_STROBE_START && strobe_busy == false ) {
            //запуск только если оба таймера завершили работу
            strobe_busy = true;
            osTimerStart( tmr_up, TIME_CYCLE );
           }
        //событие таймера увеличение яркости
        if ( event == EVN_COLOR_STROBE_UP ) {
            if ( strobe_bright < MAX_BRIGHT )
                strobe_bright += config.strobe_smooth;
            if ( strobe_bright > MAX_BRIGHT ) {
                strobe_bright = MAX_BRIGHT;
                osTimerStop( tmr_up );
                osTimerStart( tmr_dn, TIME_CYCLE );
               }
           }
        //событие таймера уменьшение яркости
        if ( event == EVN_COLOR_STROBE_DN ) {
            if ( strobe_bright > MIN_BRIGHT )
                strobe_bright -= config.strobe_smooth;
            if ( strobe_bright <= MIN_BRIGHT ) {
                strobe_bright = MIN_BRIGHT;
                osTimerStop( tmr_dn );
                strobe_busy = false;
               }
           }
        //вывод данных на ленту
        if ( event & EVN_COLOR_STROBE_UP || event & EVN_COLOR_STROBE_DN )
            Animation();
       }
 }

//*************************************************************************************************
// Задача управления режимом "цветная подсветка", интервал выполнения: time_cycle 
//*************************************************************************************************
static void TaskLighting( void *argument ) {

    uint8_t i;

    for ( ;; ) {
        osDelay( time_cycle );
        if ( config.current_mode != MODE_COLOR_LIGHTING )
            continue;
        switch ( config.light_mode ) {
            case LIGHTING_ONE_COLOR: 
                //заполнение выбранным цветом и выбранной насыщенности
                for ( i = 0; i < CFG_LED_TOTAL_CNT; i++ ) 
                    color_led[i] = HSVtoRGB( config.light_color, config.light_sat, MAX_BRIGHT );
                WS2812Show( (LRGB *)&color_led );
                break;
            case LIGHTING_SEL_COLOR:
                //заполнение одним цветом с последовательным перебором и выбранной насыщенности
                osDelay( config.color_speed );
                if ( ++this_color > MAX_COLOR ) 
                    this_color = MIN_COLOR;
                for ( i = 0; i < CFG_LED_TOTAL_CNT; i++)
                    color_led[i] = HSVtoRGB( this_color, config.light_sat, MAX_BRIGHT );
                WS2812Show( (LRGB *)&color_led );
                break;
            case LIGHTING_RAINBOW:
                //заполнение последовательным цветом палитры радуги
                osDelay( 30 );
                this_color += config.rainbow_period;
                if ( this_color > MAX_COLOR )
                    this_color = MIN_COLOR;
                if ( this_color < MIN_COLOR )
                    this_color = MAX_COLOR;
                rainbow_steps = this_color;
                for ( i = 0; i < CFG_LED_TOTAL_CNT; i++ ) {
                    color_led[i] = HSVtoRGB( rainbow_steps, MAX_SATURATION, MAX_BRIGHT );
                    rainbow_steps += (uint8_t)floor( config.rainbow_step2 );
                    if ( rainbow_steps > 255 )
                        rainbow_steps = 0;
                    if ( rainbow_steps < 0 )
                        rainbow_steps = 255;
                   }
                WS2812Show( (LRGB *)&color_led );
                break;
            case LIGHTING_END: 
                break;
           }
       }
 }

//*************************************************************************************************
// Задача фильтра уровня входного сигнала
//*************************************************************************************************
static void TaskLevel( void *argument ) {

    for ( ;; ) {
        left_level = GetAudio( config.type_source, AUDIO_LEFT );
        right_level = GetAudio( config.type_source, AUDIO_RIGHT );
        if ( config.type_source == SOURCE_MIC ) {
            //ограничиваем диапазон для микрофона
            left_level = MapInt( left_level, config.low_mic_level, MAX_LEVEL, 0, MAX_LEVEL );
            right_level = MapInt( right_level, config.low_mic_level, MAX_LEVEL, 0, MAX_LEVEL );
           }
        else {
            //ограничиваем диапазон для линейного входа
            left_level = ConstrainInt( left_level, 0, MAX_LEVEL );
            right_level = ConstrainInt( right_level, 0, MAX_LEVEL );
           }
        //БИХ фильтр (рекурсивный фильтр с бесконечной импульсной характеристикой) Y(n) = Alfa * Y(n-1) + Beta * X(n), 
        //config.smooth - значение "Alfa", ( 1 - config.smooth ) - значение "Beta"
        left_level_iir = ( (float)left_level * config.smooth ) + left_level_iir * ( 1 - config.smooth );
        right_level_iir = ( (float)right_level * config.smooth ) + right_level_iir * ( 1 - config.smooth );
        osDelay( TIME_CYCLE_LEVEL );
       }
 }

//*************************************************************************************************
// Задача управления скоростью бегущих частот
//*************************************************************************************************
static void TaskRunning( void *argument ) {

    for ( ;; ) {
        //задержка для формирования скорости переключения
        osDelay( config.running_speed );
        ModeRunning();
       }
 }

//*************************************************************************************************
// Функция обратного вызова таймера - режим "стробоскоп", увеличение яркости
//*************************************************************************************************
static void Timer1CallBack( void *arg ) {

    osEventFlagsSet( strobe_event, EVN_COLOR_STROBE_UP );
 }
 
//*************************************************************************************************
// Функция обратного вызова таймера - режим "стробоскоп", уменьшение яркости
//*************************************************************************************************
static void Timer2CallBack( void *arg ) {

    osEventFlagsSet( strobe_event, EVN_COLOR_STROBE_DN );
 }

//*************************************************************************************************
// Функция обратного вызова таймера - длительность отсутсвия аудио сигнала
//*************************************************************************************************
static void Timer3CallBack( void *arg ) {

    Audio( AUDIO_OFF );
    audio_signal = false;
 }

//*************************************************************************************************
// Основной цикл обработки
//*************************************************************************************************
static void MainColor( void ) {

    uint8_t i, brt;
    uint16_t size;
    float threshold;

    //проверка наличия аудиосигнала
    if ( left_level_iir > CFG_LEVEL_MIN || right_level_iir > CFG_LEVEL_MIN ) {
        //наличие сигнала
        Audio( AUDIO_ON );
        audio_signal = true;
        osTimerStop( tmr_sqr );
       }
    if ( left_level_iir < CFG_LEVEL_MIN && right_level_iir < CFG_LEVEL_MIN ) {
        //отсутствие сигнала
        if ( !osTimerIsRunning( tmr_sqr ) && config.current_mode != MODE_COLOR_LIGHTING )
            osTimerStart( tmr_sqr, TIME_AUDIO_PAUSE );
        if ( config.current_mode == MODE_COLOR_LIGHTING )
            Audio( AUDIO_OFF );
       }
    
    if ( mode_ctrl == CNTRL_MODE_OFF )
        return;
    //режим "шкала громкости" градиент и радуга
    if ( config.current_mode == MODE_VOLUME_GRADIENT || config.current_mode == MODE_VOLUME_RAINBOW ) {
        //преобразуем уровень сигнала в длину ленты
        left_lenght = MapInt( left_level_iir, 0, 80, 0, CFG_LED_PER_LINE );
        right_lenght = MapInt( right_level_iir, 0, 80, 0, CFG_LED_PER_LINE );
        //установка яркости при отсутствии аудиосигнала
        if ( audio_signal == false ) {
            if ( config.empty_bright > 5 ) {
                for ( i = 0; i < CFG_LED_TOTAL_CNT; i++ )
                    color_led[i] = HSVtoRGB( CFG_EMPTY_COLOR, MAX_SATURATION, config.empty_bright );
               }
           }
        Animation(); //отрисовать
        WS2812Show( (LRGB *)&color_led );
       }

    //режимы: "цветомузыка 1/2/3х3, "бегущих частот", "анализатор спектра", "стробоскоп"
    if ( config.current_mode == MODE_COLOR_MUSIC1 || config.current_mode == MODE_COLOR_MUSIC2 || 
         config.current_mode == MODE_COLOR_MUSIC3 || config.current_mode == MODE_RUNNING_FREQ || 
         config.current_mode == MODE_STROBOSCOPE1 || config.current_mode == MODE_STROBOSCOPE3 || 
         config.current_mode == MODE_SPECTR_ANALYZER ) {
        //обработка данных БПФ
        if ( FFTDataCalc( &size ) == NULL )
            return;
        //поиск максимального уровня для низких частот, выборка с 1 по 5 тон
        level_band[LOW_FREQ] = 0;
        for ( i = 1; i < 6; i++ ) {
            //максимальный уровень для регулируемой фильтрации
            if ( freq_data[i] > level_band[LOW_FREQ] ) 
                level_band[LOW_FREQ] = freq_data[i];
           }
        //поиск максимального уровня для средних частот, выборка с 6 по 10 тон
        level_band[MED_FREQ] = 0;
        for ( i = 6; i < 11; i++ ) {
            //максимальный уровень для регулируемой фильтрации
            if ( freq_data[i] > level_band[MED_FREQ] )
                level_band[MED_FREQ] = freq_data[i];
           }
        //поиск максимального уровня для высоких частот, выборка с 11 по 31 тон
        level_band[HIGH_FREQ] = 0;
        for ( i = 11; i < FFT_RES_SAMPLES; i++ ) {
            //максимальный уровень для регулируемой фильтрации
            if ( freq_data[i] > level_band[HIGH_FREQ] )
                level_band[HIGH_FREQ] = freq_data[i];
           }
        //проверка наличия спектра аудиосигнала
        if ( level_band[LOW_FREQ] && level_band[MED_FREQ] && level_band[HIGH_FREQ] ) {
            level_band_avg[LOW_FREQ] = 0;
            //поиск максимального уровня для низких частот, выборка с 1 по 5 тон
            for ( i = 1; i < 6; i++ ) {
                //максимальный уровень для фиксированного коэффициента фильтрации
                if ( freq_data_avg[i] > level_band_avg[LOW_FREQ] ) 
                    level_band_avg[LOW_FREQ] = freq_data_avg[i];
               }
            //поиск максимального уровня для средних частот, выборка с 6 по 10 тон
            level_band_avg[MED_FREQ] = 0;
            for ( i = 6; i < 11; i++ ) {
                //максимальный уровень для фиксированного коэффициента фильтрации
                if ( freq_data_avg[i] > level_band_avg[MED_FREQ] ) 
                    level_band_avg[MED_FREQ] = freq_data_avg[i];
               }
            //поиск максимального уровня для высоких частот, выборка с 11 по 31 тон
            level_band_avg[HIGH_FREQ] = 0;
            for ( i = 11; i < FFT_RES_SAMPLES; i++ ) {
                //максимальный уровень для фиксированного коэффициента фильтрации
                if ( freq_data_avg[i] > level_band_avg[HIGH_FREQ] ) 
                    level_band_avg[HIGH_FREQ] = freq_data_avg[i];
               }
            //преобразование уровня частоты в яркость масштабированием при наличии аудиосигнала
            if ( config.current_mode == MODE_COLOR_MUSIC1 || config.current_mode == MODE_COLOR_MUSIC2 ||
                 config.current_mode == MODE_COLOR_MUSIC3 || config.current_mode == MODE_STROBOSCOPE3 || 
                 config.current_mode == MODE_SPECTR_ANALYZER ) {
                for ( i = 0; i < 3; i++ ) {
                    //для разных частот верхний порог разный т.к. разная частота распределения уровней см. файл: statistic_level_band.xlsx
                    if ( i == LOW_FREQ )
                        brt = MapInt( level_band[i], 0, MAX_LEVEL_LOW, 0, MAX_BRIGHT_SCALING );
                    if ( i == MED_FREQ )
                        brt = MapInt( level_band[i], 0, MAX_LEVEL_MED, 0, MAX_BRIGHT_SCALING );
                    if ( i == HIGH_FREQ )
                        brt = MapInt( level_band[i], 0, MAX_LEVEL_HIGH, 0, MAX_BRIGHT_SCALING );
                    if ( level_band[i] )
                        bright_freq[i] = brt;
                    if ( brt < config.empty_bright )
                        bright_freq[i] = config.empty_bright;
                   }
               }
               
            #if DEBUG_THRESHOLD == 1 && defined( FW_DEBUG )
            sprintf( buffer, "\r\n* %3u %3u %3u ", level_band[LOW_FREQ], level_band[MED_FREQ], level_band[HIGH_FREQ] );
            UartSendStr( buffer );
            #endif
           }

        //проверка на наличие превышения порога сигнала в разрезе частот
        for ( i = 0; i < 3; i++ ) {
            //плавное уменьшение яркости до значения установленного в config.empty_bright
            if ( bright_freq[i] > config.empty_bright ) {
                bright_freq[i] -= CFG_SMOOTH_STEP;
                running_flag[i] = true;
                #if DEBUG_SMOOTH_BRIGHT == 1 && defined( FW_DEBUG )
                sprintf( buffer, "%u - %3u ", i,  bright_freq[i] < config.empty_bright ? 0 : bright_freq[i] );
                UartSendStr( buffer );
                #endif
               }
            if ( bright_freq[i] < config.empty_bright ) {
                bright_freq[i] = config.empty_bright;
                running_flag[i] = true;
               }
            //проверка на превышение порога для формирования максимальной яркости
            if ( config.current_mode == MODE_STROBOSCOPE1 || config.current_mode == MODE_STROBOSCOPE3 || config.current_mode == MODE_RUNNING_FREQ )
                threshold = config.coef_thrsh_stb;
            else threshold = config.coef_threshold;
            if ( (float)level_band[i] > ( level_band_avg[i] * threshold/*config.coef_threshold*/ ) && level_band[i] > level_band_prev[i] ) {
                bright_freq[i] = MAX_BRIGHT;
                running_flag[i] = true;
                color_music_flash[i] = true;
                //режим стробоскопа один цвет
                if ( config.current_mode == MODE_STROBOSCOPE1 ) {
                    //отправляем событие запуска стробоскопа в зависимости от частоты
                    if ( config.freq_mode == ALL_FREQUENCY )
                        osEventFlagsSet( strobe_event, EVN_COLOR_STROBE_START );
                    if ( config.freq_mode == LOW_FREQUENCY && i == LOW_FREQ )
                        osEventFlagsSet( strobe_event, EVN_COLOR_STROBE_START );
                    if ( config.freq_mode == MED_FREQUENCY && i == MED_FREQ )
                        osEventFlagsSet( strobe_event, EVN_COLOR_STROBE_START );
                    if ( config.freq_mode == HIGH_FREQUENCY && i == HIGH_FREQ )
                        osEventFlagsSet( strobe_event, EVN_COLOR_STROBE_START );
                   }
                #if DEBUG_THRESHOLD == 1 && defined( FW_DEBUG )
                sprintf( buffer, " [%u-%5.2f]", i, level_band_avg[i] * threshold );
                UartSendStr( buffer );
                #endif
               } 
            ////////////////else color_music_flash[i] = false;
           }

        #if DEBUG_SMOOTH_BRIGHT == 1 && defined( FW_DEBUG )
        UartSendStr( "\r\n" );
        #endif

        //т.к. фильтр БИХ с фиксированным коэффициентом дает задержку нарастания/спада уровня сигнала
        //для исключения срабатывания при снижении уровня сигнала (фильтр не успел накопить значение 
        //актуального сигнала) добавим фиксацию предыдущего значения для фильтра БИХ с быстрым накоплением результата
        level_band_prev[LOW_FREQ] = level_band[LOW_FREQ];
        level_band_prev[MED_FREQ] = level_band[MED_FREQ];
        level_band_prev[HIGH_FREQ] = level_band[HIGH_FREQ]; 

        Animation();
        if ( config.current_mode != MODE_RUNNING_FREQ )
            WS2812Show( (LRGB *)&color_led );
      }
 }

//*************************************************************************************************
// Функция заполняет цветом массив данных для светодиодов в зависимости от режима работы
//*************************************************************************************************
void Animation( void ) {

    uint8_t i;
    CRGB que_rgb, crgb, crgb_l, crgb_m, crgb_h;

    switch ( config.current_mode ) {
        //режим - 0, "цветная подсветка"
        case MODE_COLOR_LIGHTING:
            break;

        //режимы - 1, "шкала громкости" (градиент)
        case MODE_VOLUME_GRADIENT:
            //левый канал
            for ( i = 0; i < CFG_LED_PER_LINE; i++ ) {
                if ( i < left_lenght )
                    //заливка градиентом пропорционально уровню сигнала по палитре от зелёного к красному
                    crgb = ColorFromPalette( (CRGBPalette16 *)&level_colors, ( i * LEVEL_COLOR ), MAX_BRIGHT, LINEARBLEND );
                else crgb = HSVtoRGB( CFG_EMPTY_COLOR, MAX_SATURATION, config.empty_bright ); //заливка фоновым цветом при отсутствии сигнала 
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE1 ) ] = crgb;
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE2 ) ] = crgb;
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE3 ) ] = crgb;
               }
            //правый канал
            for ( i = 0; i < CFG_LED_PER_LINE; i++ ) {
                if ( i < right_lenght )
                    //заливка градиентом пропорционально уровню сигнала по палитре от зелёного к красному
                    crgb = ColorFromPalette( (CRGBPalette16 *)&level_colors, ( i * LEVEL_COLOR ), MAX_BRIGHT, LINEARBLEND );
                else crgb = HSVtoRGB( CFG_EMPTY_COLOR, MAX_SATURATION, config.empty_bright ); //заливка фоновым цветом при отсутствии сигнала
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE4 ) ] = crgb;
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE5 ) ] = crgb;
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE6 ) ] = crgb;
               }
            break;

        //режим - 2, "шкала громкости" (радуга)
        case MODE_VOLUME_RAINBOW:
            if ( ++rainbow_loop > RAINBOW_LOOP ) {
                //смены шага цвета радуги каждые RAINBOW_LOOP цикла
                rainbow_loop = 0;
                hue = floor( (float)hue + config.rainbow_step );
               }
            //левый канал
            for ( i = 0; i < CFG_LED_PER_LINE; i++ ) {
                if ( i < left_lenght )
                    //заливка градиентом пропорционально уровню сигнала по палитре от зелёного к красному
                    crgb = ColorFromPalette( (CRGBPalette16 *)&rainbow_colors, ( i * LEVEL_COLOR ) - hue, MAX_BRIGHT, LINEARBLEND );
                else crgb = HSVtoRGB( CFG_EMPTY_COLOR, MAX_SATURATION, config.empty_bright ); //заливка фоновым цветом при отсутствии сигнала 
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE1 ) ] = crgb;
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE2 ) ] = crgb;
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE3 ) ] = crgb;
               }
            //правый канал
            for ( i = 0; i < CFG_LED_PER_LINE; i++ ) {
                if ( i < right_lenght )
                    //заливка градиентом пропорционально уровню сигнала по палитре от зелёного к красному
                    crgb = ColorFromPalette( (CRGBPalette16 *)&rainbow_colors, ( i * LEVEL_COLOR ) - hue, MAX_BRIGHT, LINEARBLEND );
                else crgb = HSVtoRGB( CFG_EMPTY_COLOR, MAX_SATURATION, config.empty_bright ); //заливка фоновым цветом при отсутствии сигнала
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE4 ) ] = crgb;
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE5 ) ] = crgb;
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE6 ) ] = crgb;
               }
            break;

        //режим - 3, "цветомузыка" (чередование частот через 1)
        case MODE_COLOR_MUSIC1:
            crgb_l = HSVtoRGB( CFG_LOW_COLOR, MAX_SATURATION, bright_freq[LOW_FREQ] );
            crgb_m = HSVtoRGB( CFG_MED_COLOR, MAX_SATURATION, bright_freq[MED_FREQ] );
            crgb_h = HSVtoRGB( CFG_HIGH_COLOR, MAX_SATURATION, bright_freq[HIGH_FREQ] );
            for ( i = 0; i < CFG_LED_PER_LINE; i++ ) {
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE1 ) ] = crgb_l;
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE2 ) ] = crgb_m;
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE3 ) ] = crgb_h;
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE4 ) ] = crgb_l;
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE5 ) ] = crgb_m;
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE6 ) ] = crgb_h;
               }
            break;

        //режим - 4, "цветомузыка" (чередование частот через 2)
        case MODE_COLOR_MUSIC2:
            crgb_l = HSVtoRGB( CFG_LOW_COLOR, MAX_SATURATION, bright_freq[LOW_FREQ] );
            crgb_m = HSVtoRGB( CFG_MED_COLOR, MAX_SATURATION, bright_freq[MED_FREQ] );
            crgb_h = HSVtoRGB( CFG_HIGH_COLOR, MAX_SATURATION, bright_freq[HIGH_FREQ] );
            for ( i = 0; i < CFG_LED_PER_LINE; i++ ) {
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE1 ) ] = crgb_l;
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE2 ) ] = crgb_l;
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE3 ) ] = crgb_m;
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE4 ) ] = crgb_m;
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE5 ) ] = crgb_h;
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE6 ) ] = crgb_h;
               }
            break;

        //режим - 5, "цветомузыка" (чередование частотот 3х3 сегмента)
        case MODE_COLOR_MUSIC3:
            crgb_l = HSVtoRGB( CFG_LOW_COLOR, MAX_SATURATION, bright_freq[LOW_FREQ] );
            crgb_m = HSVtoRGB( CFG_MED_COLOR, MAX_SATURATION, bright_freq[MED_FREQ] );
            crgb_h = HSVtoRGB( CFG_HIGH_COLOR, MAX_SATURATION, bright_freq[HIGH_FREQ] );
            if ( shift_color == 1 ) {
                crgb = crgb_m;
                crgb_m = crgb_l;
                crgb_l = crgb_h;
                crgb_h = crgb;
               }
            if ( shift_color == 2 ) {
                crgb = crgb_h;
                crgb_h = crgb_l;
                crgb_l = crgb_m;
                crgb_m = crgb;
               }
            //переключение чередование сегментов
            if ( ++shift_cnt > COUNT_CHANGE_SEG ) {
                shift_cnt = 0;
                shift_color++;
                if ( shift_color > 2 )
                    shift_color = 0;
               }
            //набор светодиодов 0 - 10
            for ( i = RGB_SEGMENT1; i < RGB_SEGMENT2; i++ ) {
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE1 ) ] = crgb_l;
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE2 ) ] = crgb_l;
               }
            for ( i = RGB_SEGMENT2; i < RGB_SEGMENT3; i++ ) {
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE1 ) ] = crgb_m;
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE2 ) ] = crgb_m;
               }
            for ( i = RGB_SEGMENT3; i < CFG_LED_PER_LINE; i++ ) {
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE1 ) ] = crgb_h;
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE2 ) ] = crgb_h;
               }
            //набор светодиодов 11 - 21
            for ( i = RGB_SEGMENT1; i < RGB_SEGMENT2; i++ ) {
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE3 ) ] = crgb_h;
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE4 ) ] = crgb_h;
               }
            for ( i = RGB_SEGMENT2; i < RGB_SEGMENT3; i++ ) {
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE3 ) ] = crgb_l;
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE4 ) ] = crgb_l;
               }
            for ( i = RGB_SEGMENT3; i < CFG_LED_PER_LINE; i++ ) {
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE3 ) ] = crgb_m;
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE4 ) ] = crgb_m;
               }
            //набор светодиодов 22 - 32
            for ( i = RGB_SEGMENT1; i < RGB_SEGMENT2; i++ ) {
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE5 ) ] = crgb_m;
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE6 ) ] = crgb_m;
               }
            for ( i = RGB_SEGMENT2; i < RGB_SEGMENT3; i++ ) {
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE5 ) ] = crgb_h;
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE6 ) ] = crgb_h;
               }
            for ( i = RGB_SEGMENT3; i < CFG_LED_PER_LINE; i++ ) {
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE5 ) ] = crgb_l;
                color_led[ i + ( CFG_LED_PER_LINE * RGB_LINE6 ) ] = crgb_l;
               }
            break;

        //режим - 6, "бегущих частот"
        case MODE_RUNNING_FREQ:
            switch ( config.freq_mode ) {
                case ALL_FREQUENCY:
                    if ( running_flag[LOW_FREQ] ) {
                        que_rgb = HSVtoRGB( CFG_LOW_COLOR, MAX_SATURATION, bright_freq[LOW_FREQ] );
                        osMessageQueuePut( run_que, &que_rgb, 0, 0 );
                        running_flag[LOW_FREQ] = false;
                       }
                    if ( running_flag[MED_FREQ] ) {
                        que_rgb = HSVtoRGB( CFG_MED_COLOR, MAX_SATURATION, bright_freq[MED_FREQ] );
                        osMessageQueuePut( run_que, &que_rgb, 0, 0 );
                        running_flag[MED_FREQ] = false;
                       }
                    if ( running_flag[HIGH_FREQ] ) {
                        que_rgb = HSVtoRGB( CFG_HIGH_COLOR, MAX_SATURATION, bright_freq[HIGH_FREQ] );
                        osMessageQueuePut( run_que, &que_rgb, 0, 0 );
                        running_flag[HIGH_FREQ] = false;
                       }
                    break;
                case LOW_FREQUENCY:
                    if ( running_flag[LOW_FREQ] ) {
                        que_rgb = HSVtoRGB( CFG_LOW_COLOR, MAX_SATURATION, bright_freq[LOW_FREQ] );
                        osMessageQueuePut( run_que, &que_rgb, 0, 0 );
                        running_flag[LOW_FREQ] = false;
                       }
                    break;
                case MED_FREQUENCY:
                    if ( running_flag[MED_FREQ] ) {
                        que_rgb = HSVtoRGB( CFG_MED_COLOR, MAX_SATURATION, bright_freq[MED_FREQ] );
                        osMessageQueuePut( run_que, &que_rgb, 0, 0 );
                        running_flag[MED_FREQ] = false;
                       }
                    break;
                case HIGH_FREQUENCY:
                    if ( running_flag[HIGH_FREQ] ) {
                        que_rgb = HSVtoRGB( CFG_HIGH_COLOR, MAX_SATURATION, bright_freq[HIGH_FREQ] );
                        osMessageQueuePut( run_que, &que_rgb, 0, 0 );
                        running_flag[HIGH_FREQ] = false;
                       }
                    break;
                case END_FREQUENCY:
                    break;
               }
            break;

        //режим - 7, режим "cтробоскоп" три цвета
        case MODE_STROBOSCOPE3:
            switch ( config.freq_mode ) {
                case ALL_FREQUENCY: //3 частоты
                    if ( color_music_flash[HIGH_FREQ] ) {
                        HighFreq();
                        color_music_flash[HIGH_FREQ] = false;
                       }
                    else if ( color_music_flash[MED_FREQ] ) {
                        MedFreq();
                        color_music_flash[MED_FREQ] = false;
                       }
                    else if ( color_music_flash[LOW_FREQ] ) {
                        LowFreq();
                        color_music_flash[LOW_FREQ] = false;
                       }
                    else Silence();
                    break;
                case LOW_FREQUENCY: //низкие частоты
                    if ( color_music_flash[LOW_FREQ] ) {
                        LowFreq();
                        color_music_flash[LOW_FREQ] = false;
                       }
                    else Silence();
                    break;
                case MED_FREQUENCY: //средние частоты
                    if ( color_music_flash[MED_FREQ] ) {
                        MedFreq();
                        color_music_flash[MED_FREQ] = false;
                       }
                    else Silence();
                    break;
                case HIGH_FREQUENCY: //высокие частоты
                    if ( color_music_flash[HIGH_FREQ] ) {
                        HighFreq();
                        color_music_flash[HIGH_FREQ] = false;
                       }
                    else Silence();
                    break;
                case END_FREQUENCY:
                    break;
               }
            break;

        //режим - 8, "cтробоскоп" один цвет (белый)
        case MODE_STROBOSCOPE1:
            if ( strobe_bright > 0 )
                for ( i = 0; i < CFG_LED_TOTAL_CNT; i++ )
                    color_led[i] = HSVtoRGB( CFG_STROBE_COLOR, CFG_STROBE_SAT, strobe_bright );
            else
                for ( i = 0; i < CFG_LED_TOTAL_CNT; i++ )
                    color_led[i] = HSVtoRGB( CFG_EMPTY_COLOR, MAX_SATURATION, config.empty_bright );
            break;

        //режим - 9, "анализатор спектра"
        case MODE_SPECTR_ANALYZER:
            for ( i = 0; i < CFG_LED_PER_LINE; i++ ) {
                if ( audio_signal == true )
                    if ( i >= FFT_RES_SAMPLES - 1 )
                        //т.к. ширина спектра (32-1) меньше кол-ва светодиодов (33) в последние 3 светодиода дублируем значение из 32 элемента спектра
                        crgb = ColorFromPalette( (CRGBPalette16 *)&speckr_colors, ( MAX_COLOR / CFG_LED_PER_LINE ) * i + 1, MapInt( freq_data[FFT_RES_SAMPLES - 1], 0, 120, 0, MAX_COLOR ), LINEARBLEND );
                    else crgb = ColorFromPalette( (CRGBPalette16 *)&speckr_colors, ( MAX_COLOR / CFG_LED_PER_LINE ) * i + 1, MapInt( freq_data[i + 1], 0, 120, 0, MAX_COLOR ), LINEARBLEND );
                else crgb = HSVtoRGB( CFG_EMPTY_COLOR, MAX_SATURATION, config.empty_bright );
                SetColor( i, crgb );
               }
            break;
      }
 }

//*************************************************************************************************
// Функция выполняет перемещение цвета в режиме "бегущих частот"
//*************************************************************************************************
static void ModeRunning( void ) {

    CRGB crgb;
    uint8_t i;
    osStatus_t status;

    if ( config.current_mode != MODE_RUNNING_FREQ || mode_ctrl == CNTRL_MODE_OFF )
        return;
    //перемещение цвета по всем линейкам синхронно
    for ( i = 0; i < ( CFG_LED_PER_LINE - 1 ); i++ ) {
        color_led[( CFG_LED_PER_LINE * RGB_LINE2 ) - i - 1] = color_led[( CFG_LED_PER_LINE * RGB_LINE2 ) - i - 2];
        color_led[( CFG_LED_PER_LINE * RGB_LINE3 ) - i - 1] = color_led[( CFG_LED_PER_LINE * RGB_LINE3 ) - i - 2];
        color_led[( CFG_LED_PER_LINE * RGB_LINE4 ) - i - 1] = color_led[( CFG_LED_PER_LINE * RGB_LINE4 ) - i - 2];
        color_led[( CFG_LED_PER_LINE * RGB_LINE5 ) - i - 1] = color_led[( CFG_LED_PER_LINE * RGB_LINE5 ) - i - 2];
        color_led[( CFG_LED_PER_LINE * RGB_LINE6 ) - i - 1] = color_led[( CFG_LED_PER_LINE * RGB_LINE6 ) - i - 2];
        color_led[CFG_LED_TOTAL_CNT - i - 1] = color_led[CFG_LED_TOTAL_CNT - i - 2];
       }
    status = osMessageQueueGet( run_que, &crgb, NULL, 0 );
    if ( status == osOK )
        SetColor( 0, crgb );
    else if ( audio_signal == false )
        SetColor( 0, HSVtoRGB( CFG_EMPTY_COLOR, MAX_SATURATION, config.empty_bright ) );
    WS2812Show( (LRGB *)&color_led );
 }

//*************************************************************************************************
// Функция управления режимами работы
//-------------------------------------------------------------------------------------------------
// uint8_t key    - код нажатой клавиши
// retrun = true  - код клавиши обработан (изменен режим работы)
//        = false - код клавиши не меняет режим работы
//*************************************************************************************************
bool ColorMode( uint8_t key ) {

    bool result = true;

    //установка режима
    switch ( key ) {
        case KEY_0: //режим "цветная подсветка"
            time_cycle = TIME_CYCLE_LIGHT;
            config.current_mode = MODE_COLOR_LIGHTING;
            PAR_DEBUG( PAR_CURRENT_MODE );
            PAR_DEBUG( PAR_LIGHT_MODE );
            PAR_DEBUG( PAR_LIGHT_SAT );
            PAR_DEBUG( PAR_RAINBOW_STEP2 );
            break;
        case KEY_1: //режим "шкала громкости" (градиент)
            time_cycle = TIME_CYCLE_VU;
            config.current_mode = MODE_VOLUME_GRADIENT;
            PAR_DEBUG( PAR_CURRENT_MODE );
            PAR_DEBUG( PAR_SMOOTH );
            PAR_DEBUG( PAR_EMPTY_BRIGHT );
            break;
        case KEY_2: //режим "шкала громкости" (радуга)
            time_cycle = TIME_CYCLE;
            config.current_mode = MODE_VOLUME_RAINBOW;
            PAR_DEBUG( PAR_CURRENT_MODE );
            PAR_DEBUG( PAR_SMOOTH );
            PAR_DEBUG( PAR_EMPTY_BRIGHT );
            PAR_DEBUG( PAR_RAINBOW_STEP );
            break;
        case KEY_3: //режим "цветомузыка" (чередование частот через 1)
            time_cycle = TIME_CYCLE;
            config.current_mode = MODE_COLOR_MUSIC1;
            PAR_DEBUG( PAR_CURRENT_MODE );
            PAR_DEBUG( PAR_SMOOTH_FREQ );
            PAR_DEBUG( PAR_COEF_THRESHOLD );
            break;
        case KEY_4: //режим "цветомузыка" (чередование частот через 2)
            time_cycle = TIME_CYCLE;
            config.current_mode = MODE_COLOR_MUSIC2;
            PAR_DEBUG( PAR_CURRENT_MODE );
            PAR_DEBUG( PAR_SMOOTH_FREQ );
            PAR_DEBUG( PAR_COEF_THRESHOLD );
            break;
        case KEY_5: //режим "цветомузыка" (чередование частотот 3х3 сегмента)
            time_cycle = TIME_CYCLE;
            config.current_mode = MODE_COLOR_MUSIC3;
            PAR_DEBUG( PAR_CURRENT_MODE );
            PAR_DEBUG( PAR_SMOOTH_FREQ );
            PAR_DEBUG( PAR_COEF_THRESHOLD );
            break;
        case KEY_6: //режим "бегущих частот"
            time_cycle = TIME_CYCLE;
            config.current_mode = MODE_RUNNING_FREQ;
            PAR_DEBUG( PAR_CURRENT_MODE );
            PAR_DEBUG( PAR_FREQ_MODE );
            PAR_DEBUG( PAR_RUNNING_SPEED );
            PAR_DEBUG( PAR_COEF_THRSH_STB );
            break;
        case KEY_7: //режим "cтробоскоп" три цвета
            time_cycle = TIME_CYCLE;
            config.current_mode = MODE_STROBOSCOPE3;
            PAR_DEBUG( PAR_CURRENT_MODE );
            PAR_DEBUG( PAR_FREQ_MODE );
            PAR_DEBUG( PAR_SMOOTH_FREQ );
            PAR_DEBUG( PAR_COEF_THRSH_STB );
            break;
        case KEY_8: //режим "cтробоскоп" один цвет
            time_cycle = TIME_CYCLE;
            config.current_mode = MODE_STROBOSCOPE1;
            PAR_DEBUG( PAR_CURRENT_MODE );
            PAR_DEBUG( PAR_FREQ_MODE );
            PAR_DEBUG( PAR_STROBE_SMOOTH );
            PAR_DEBUG( PAR_COEF_THRSH_STB );
            break;
        case KEY_9: //режим "анализатор спектра"
            time_cycle = TIME_CYCLE;
            config.current_mode = MODE_SPECTR_ANALYZER;
            PAR_DEBUG( PAR_CURRENT_MODE );
            break;
        //смена подрежима
        case KEY_HASH:
            switch ( config.current_mode ) {
                case MODE_VOLUME_GRADIENT:
                case MODE_VOLUME_RAINBOW:
                case MODE_COLOR_MUSIC1:
                case MODE_COLOR_MUSIC2:
                case MODE_COLOR_MUSIC3:
                case MODE_SPECTR_ANALYZER:
                    result = false;
                    break;
                case MODE_STROBOSCOPE1:
                case MODE_STROBOSCOPE3:
                case MODE_RUNNING_FREQ: 
                    //смена подрежима: 3 частоты/низкие/средние/высокие
                    if ( ++config.freq_mode >= END_FREQUENCY ) 
                        config.freq_mode = ALL_FREQUENCY;
                    PAR_DEBUG( PAR_FREQ_MODE );
                    break;
                case MODE_COLOR_LIGHTING: 
                    //смена подрежима подсветки 
                    if ( ++config.light_mode >= LIGHTING_END )
                        config.light_mode = LIGHTING_ONE_COLOR;
                    PAR_DEBUG( PAR_LIGHT_MODE );
                    break;
               }
            break; //end case KEY_HASH

        case KEY_UP:
            switch ( config.current_mode ) {
                //режим "шкала громкости" (градиент) - яркость "не горящих" светодиодов
                case MODE_VOLUME_GRADIENT:
                    ParamChange( PAR_EMPTY_BRIGHT, PAR_INC );
                    PAR_DEBUG( PAR_EMPTY_BRIGHT );
                    break;
                //режим "шкала громкости" (радуга) - шаг изменения цвета радуги
                case MODE_VOLUME_RAINBOW:
                    ParamChange( PAR_RAINBOW_STEP, PAR_INC );
                    PAR_DEBUG( PAR_RAINBOW_STEP );
                    break;
                //режим "цветомузыка" (1/2/3x3) - коэффициент порога для формирования "вспышки" цвета
                case MODE_COLOR_MUSIC1:
                case MODE_COLOR_MUSIC2:
                case MODE_COLOR_MUSIC3:
                    ParamChange( PAR_COEF_THRESHOLD, PAR_INC );
                    PAR_DEBUG( PAR_COEF_THRESHOLD );
                    break;
                case MODE_RUNNING_FREQ:
                case MODE_STROBOSCOPE1:
                case MODE_STROBOSCOPE3:
                    ParamChange( PAR_COEF_THRSH_STB, PAR_INC );
                    PAR_DEBUG( PAR_COEF_THRSH_STB );
                    break;
                //режим "цветная подсветка"
                case MODE_COLOR_LIGHTING:
                    switch ( config.light_mode ) {
                        //яркость
                        case LIGHTING_ONE_COLOR: 
                        case LIGHTING_SEL_COLOR: 
                            ParamChange( PAR_LIGHT_SAT, PAR_INC );
                            PAR_DEBUG( PAR_LIGHT_SAT );
                            break;
                        //шаг цвета радуги
                        case LIGHTING_RAINBOW: 
                            ParamChange( PAR_RAINBOW_STEP2, PAR_INC );
                            PAR_DEBUG( PAR_RAINBOW_STEP2 );
                            break;
                        case LIGHTING_END: 
                            break;
                       }
                    break;
                //режим "анализатор спектра" - шаг цвета
                case MODE_SPECTR_ANALYZER:
                    result = false;
                    break;
               }
            break; //end case KEY_UP

        case KEY_DN:
            switch ( config.current_mode ) {
                //режим "шкал громкости" (градиент) - яркость "не горящих" светодиодов
                case MODE_VOLUME_GRADIENT:
                    //яркость "не горящих" светодиодов
                    ParamChange( PAR_EMPTY_BRIGHT, PAR_DEC );
                    PAR_DEBUG( PAR_EMPTY_BRIGHT );
                    break;
                //режим "шкала громкости" (радуга) - шаг изменения цвета радуги
                case MODE_VOLUME_RAINBOW:
                    ParamChange( PAR_RAINBOW_STEP, PAR_DEC );
                    PAR_DEBUG( PAR_RAINBOW_STEP );
                    break;
                //режим "цветомузыка" (1/2/3x3 полос) - коэффициент порога для формирования "вспышки" цвета
                case MODE_COLOR_MUSIC1: 
                case MODE_COLOR_MUSIC2:
                case MODE_COLOR_MUSIC3:
                    ParamChange( PAR_COEF_THRESHOLD, PAR_DEC );
                    PAR_DEBUG( PAR_COEF_THRESHOLD );
                    break;
                case MODE_RUNNING_FREQ:
                case MODE_STROBOSCOPE1:
                case MODE_STROBOSCOPE3:
                    ParamChange( PAR_COEF_THRSH_STB, PAR_DEC );
                    PAR_DEBUG( PAR_COEF_THRSH_STB );
                    break;
                //режим "цветная подсветка"
                case MODE_COLOR_LIGHTING:
                    switch ( config.light_mode ) {
                        //яркость
                        case LIGHTING_ONE_COLOR:
                        case LIGHTING_SEL_COLOR:
                            ParamChange( PAR_LIGHT_SAT, PAR_DEC );
                            PAR_DEBUG( PAR_LIGHT_SAT );
                            break;
                        //шаг цвета радуги
                        case LIGHTING_RAINBOW:
                            ParamChange( PAR_RAINBOW_STEP2, PAR_DEC );
                            PAR_DEBUG( PAR_RAINBOW_STEP2 );
                            break;
                        case LIGHTING_END: 
                            break;
                       }
                    break;
                //режим "анализатор спектра" - шаг цвета
                case MODE_SPECTR_ANALYZER:
                    result = false;
                    break;
               }
            break; //end case KEY_DN

        case KEY_LEFT:
            switch ( config.current_mode ) {
                //режим "шкал громкости" (градиент/радуга) - плавность анимации
                case MODE_VOLUME_GRADIENT:
                case MODE_VOLUME_RAINBOW:
                    ParamChange( PAR_SMOOTH, PAR_DEC );
                    PAR_DEBUG( PAR_SMOOTH );
                    break;
                //режим "цветомузыка" (1/2/3x3 полос) - плавности анимации частоты
                case MODE_COLOR_MUSIC1:
                case MODE_COLOR_MUSIC2:
                case MODE_COLOR_MUSIC3:
                case MODE_STROBOSCOPE3:
                    ParamChange( PAR_SMOOTH_FREQ, PAR_DEC );
                    PAR_DEBUG( PAR_SMOOTH_FREQ );
                    break;
                //режим "cтробоскоп" - плавность вкл/выкл (шаг изменения яркости)
                case MODE_STROBOSCOPE1:
                    ParamChange( PAR_STROBE_SMOOTH, PAR_DEC );
                    PAR_DEBUG( PAR_STROBE_SMOOTH );
                    break;
                //режим "цветная подсветка"
                case MODE_COLOR_LIGHTING:
                    switch ( config.light_mode ) {
                        //цвет подсветки
                        case LIGHTING_ONE_COLOR:
                            ParamChange( PAR_LIGHT_COLOR, PAR_DEC );
                            PAR_DEBUG( PAR_LIGHT_COLOR );
                            break;
                        //скорость смены цвета
                        case LIGHTING_SEL_COLOR:
                            ParamChange( PAR_COLOR_SPEED, PAR_DEC );
                            PAR_DEBUG( PAR_COLOR_SPEED );
                            break;
                        //шаг цвета радуги
                        case LIGHTING_RAINBOW:
                            ParamChange( PAR_RAINBOW_PERIOD, PAR_DEC );
                            PAR_DEBUG( PAR_RAINBOW_PERIOD );
                            break;
                        case LIGHTING_END: 
                            break;
                       }
                    break;
                //режим "бегущих частот" - скорость переключения
                case MODE_RUNNING_FREQ:
                    ParamChange( PAR_RUNNING_SPEED, PAR_DEC );
                    PAR_DEBUG( PAR_RUNNING_SPEED );
                    break;
                //режим "анализатор спектра" - шаг цвета
                case MODE_SPECTR_ANALYZER:
                    result = false;
                    break;
               }
            break; //end case KEY_LEFT

        case KEY_RIGTH:
            switch ( config.current_mode ) {
                //режим "шкал громкости" (градиент/радуга) - плавности анимации
                case MODE_VOLUME_GRADIENT:
                case MODE_VOLUME_RAINBOW:
                    ParamChange( PAR_SMOOTH, PAR_INC );
                    PAR_DEBUG( PAR_SMOOTH );
                    break;
                //режим "цветомузыка" (1/2/3x3 полос) - плавности анимации частоты
                case MODE_COLOR_MUSIC1:
                case MODE_COLOR_MUSIC2:
                case MODE_COLOR_MUSIC3:
                case MODE_STROBOSCOPE3:
                    ParamChange( PAR_SMOOTH_FREQ, PAR_INC );
                    PAR_DEBUG( PAR_SMOOTH_FREQ );
                    break;
                //режим "cтробоскоп" - плавность вкл/выкл (шаг изменения яркости)
                case MODE_STROBOSCOPE1:
                    ParamChange( PAR_STROBE_SMOOTH, PAR_INC );
                    PAR_DEBUG( PAR_STROBE_SMOOTH );
                    break;
                //режим "цветная подсветка"
                case MODE_COLOR_LIGHTING:
                    switch ( config.light_mode ) {
                        //цвет подсветки
                        case LIGHTING_ONE_COLOR:
                            ParamChange( PAR_LIGHT_COLOR, PAR_INC );
                            PAR_DEBUG( PAR_LIGHT_COLOR );
                            break;
                        //скорость смены цвета
                        case LIGHTING_SEL_COLOR:
                            ParamChange( PAR_COLOR_SPEED, PAR_INC );
                            PAR_DEBUG( PAR_COLOR_SPEED );
                            break;
                        //шаг цвета радуги
                        case LIGHTING_RAINBOW:
                            ParamChange( PAR_RAINBOW_PERIOD, PAR_INC );
                            PAR_DEBUG( PAR_RAINBOW_PERIOD );
                            break;
                        case LIGHTING_END: 
                            break;
                       }
                    break;
                //режим "бегущих частот" - скорость переключения
                case MODE_RUNNING_FREQ:
                    ParamChange( PAR_RUNNING_SPEED, PAR_INC );
                    PAR_DEBUG( PAR_RUNNING_SPEED );
                    break;
                //режим "анализатор спектра" - шаг цвета
                case MODE_SPECTR_ANALYZER:
                    result = false;
                    break;
               }
            break; //end case KEY_RIGTH
        default: 
            result = false;
            break;
       }
    return result;
 }

//*************************************************************************************************
// Заполнение цветом для низких частот
//*************************************************************************************************
static void LowFreq( void ) {

    uint8_t i;

    for ( i = 0; i < CFG_LED_TOTAL_CNT; i++ )
        color_led[i] = HSVtoRGB( CFG_LOW_COLOR, MAX_SATURATION, bright_freq[LOW_FREQ] );
}

//*************************************************************************************************
// Заполнение цветом для средних частот
//*************************************************************************************************
static void MedFreq( void ) {

    uint8_t i;

    for ( i = 0; i < CFG_LED_TOTAL_CNT; i++ )
        color_led[i] = HSVtoRGB( CFG_MED_COLOR, MAX_SATURATION, bright_freq[MED_FREQ] );
}

//*************************************************************************************************
// Заполнение цветом для высоких частот
//*************************************************************************************************
static void HighFreq( void ) {

    uint8_t i;

    for ( i = 0; i < CFG_LED_TOTAL_CNT; i++ )
        color_led[i] = HSVtoRGB( CFG_HIGH_COLOR, MAX_SATURATION, bright_freq[HIGH_FREQ] );
}

//*************************************************************************************************
// Заполнение цветом при отсутствии сигнала
//*************************************************************************************************
static void Silence( void ) {

    uint8_t i;

    for ( i = 0; i < CFG_LED_TOTAL_CNT; i++ )
        color_led[i] = HSVtoRGB( CFG_EMPTY_COLOR, MAX_SATURATION, config.empty_bright );
}

//*************************************************************************************************
// Функция пропорционально переносит значение value из текущего диапазона значений (in_min .. in_max)
// в новый диапазон (out_min .. out_max), заданный параметрами. "Нижняя граница" может быть как меньше, 
// так и больше "верхней границы". Это может быть использовано для того чтобы "перевернуть" диапазон: 
// y = MapInt( x, 1, 50, 50, 1 ) Возможно использование отрицательных значений: 
// y = MapInt( x, 1, 50, 50, -100 ) Функция MapInt() оперирует целыми числами. При пропорциональном 
// переносе дробная часть не округляется по правилами, а просто отбрасывается.
//-------------------------------------------------------------------------------------------------
// int16_t value   - значение для переноса
// int16_t in_min  - нижняя граница текущего диапазона
// int16_t in_max  - верхняя граница текущего диапазона
// int16_t out_min - нижняя граница нового диапазона, в который переноситься значение
// int16_t out_max - верхняя граница нового диапазона
//*************************************************************************************************
int16_t MapInt( int16_t value, int16_t in_min, int16_t in_max, int16_t out_min, int16_t out_max ) {

    if ( value > in_max )
        return out_max;
    if ( in_min > value )
        return out_min;
    return ( value - in_min ) * ( out_max - out_min ) / ( in_max - in_min ) + out_min;
 }

//*************************************************************************************************
// Функция проверяет и если надо задает новое значение, так чтобы оно была в 
// области допустимых значений, заданной параметрами
// x: если x лежит в пределах между a и b.
// a: если x меньше a.
// b: если x больше b.
//-------------------------------------------------------------------------------------------------
// int16_t value - проверяемое значение
// int16_t min   - нижняя граница области допустимых значений
// int16_t max   - верхняя граница области допустимых значений
//*************************************************************************************************
static int16_t ConstrainInt( int16_t value, int16_t min, int16_t max ) {

    if ( value < min )
        return min;
    if ( value > max )
        return max;
    return value;
 }

//*************************************************************************************************
// Функция конвертации цветовой модели HSV в CRGB
// https://github.com/FastLED/FastLED/wiki/Pixel-reference
// http://we.easyelectronics.ru/Soft/cvetovye-palitry-dlya-prostranstva-hsv.html
//-------------------------------------------------------------------------------------------------
// uint16_t hue   - оттенок цвета, определяет базовый цвет: 0 — 359
// uint8_t sat    - насыщенность цвета, чистота или интенсивность: 0 — 255
// uint8_t bright - яркость цвета, степень его светлоты или темноты: 0 — 255
// return RGB     - структура цвета в формате RGB
//*************************************************************************************************
static CRGB HSVtoRGB( uint16_t hue, uint8_t sat, uint8_t bright ) {

    CRGB crgb;
    uint8_t base;

    if ( sat == 0 )
        crgb.red = crgb.green = crgb.blue = bright;
    else {
        base = ( ( 255 - sat ) * bright ) >> 8;
        switch ( hue / 60 ) {
            case 0:
                crgb.red = bright;
                crgb.green = ( ( ( bright - base ) * hue ) / 60 ) + base;
                crgb.blue = base;
                break;
            case 1:
                crgb.red = ( ( ( bright - base ) * ( 60 - ( hue % 60 ) ) ) / 60) + base;
                crgb.green = bright;
                crgb.blue = base;
                break;
            case 2:
                crgb.red = base;
                crgb.green = bright;
                crgb.blue = ( ( ( bright - base ) * ( hue % 60 ) ) / 60 ) + base;
                break;
            case 3:
                crgb.red = base;
                crgb.green = ( ( ( bright - base ) * ( 60 - ( hue % 60 ) ) ) / 60 ) + base;
                crgb.blue = bright;
                break;
            case 4:
                crgb.red = ( ( ( bright - base ) * ( hue % 60 ) ) / 60 ) + base;
                crgb.green = base;
                crgb.blue = bright;
                break;
            case 5:
                crgb.red = bright;
                crgb.green = base;
                crgb.blue = ( ( ( bright - base ) * ( 60 - ( hue % 60 ) ) ) / 60 ) + base;
                break;
               }
       }
    return crgb;
 }

//*************************************************************************************************
// Функция получения цветов палитры.
// Если в палитре всего 16 явно определенных записей, можно использовать индекс от 0 до 255
// 16 явных записей палитры будут равномерно распределены по диапазону 0 до 255, а промежуточные 
// значения будут интерполироваться по RGB между соседними явными записями.
//-------------------------------------------------------------------------------------------------
// CRGBPalette16 *pal   - указатель на палитру цветов 
// uint8_t index        - индекс цвета 0 — 255
// uint8_t brightness   - яркость 0 — 255
// TBlendType blendType - тип интерполяции цвета для палитры (LINEARBLEND)
//*************************************************************************************************
static CRGB ColorFromPalette( CRGBPalette16 *pal, uint8_t index, uint8_t brightness, TBlendType blendType ) {

    CRGB crgb, *entry;

    uint8_t lo4, hi4, hi4XsizeofCRGB ;
    uint8_t f1, f2, blend;
    uint8_t red1, green1, blue1;
    uint8_t red2, green2, blue2;

    lo4 = index & 0x0F;
    hi4 = index >> 4;
    // const CRGB* entry = &(pal[0]) + hi4;
    // поскольку hi4 всегда равен 0..15, hi4 * sizeof(CRGB) может быть однобайтовым значением,
    // вместо двухбайтового int, который используется по умолчанию
    // умножаем hi4 X sizeof(CRGB), давая hi4XsizeofCRGB;
    hi4XsizeofCRGB = hi4 * sizeof( CRGB );
    // Затем мы добавляем это к указателю базового массива.
    entry = (CRGB *)( (uint8_t*)( &(pal[0]) ) + hi4XsizeofCRGB );

    blend = lo4 && ( blendType != NOBLEND );

    red1   = entry->red;
    green1 = entry->green;
    blue1  = entry->blue;

    if ( blend ) {
        if ( hi4 == 15 )
            entry = &pal->c00;
        else entry++;
        f2 = lo4 << 4;
        f1 = 255 - f2;
        
        red2 = entry->red;
        red1 = Scale8( red1, f1);
        red2 = Scale8( red2, f2);
        red1 += red2;

        green2 = entry->green;
        green1 = Scale8( green1, f1);
        green2 = Scale8( green2, f2);
        green1 += green2;

        blue2 = entry->blue;
        blue1 = Scale8( blue1, f1);
        blue2 = Scale8( blue2, f2);
        blue1 += blue2;
       }
    if ( brightness != 255 ) {
        if ( brightness ) {
            brightness++;
            //корректировка округления, поскольку яркость не равна нулю, нам не нужна логика 
            //полного scale8 можно просто scale8, а затем добавить единицу (если scale8 не 
            //фиксирован) ко всем ненулевым входным значениям.
            if( red1 )
                red1 = Scale8( red1, brightness );
            if( green1 )
                green1 = Scale8( green1, brightness );
            if( blue1 )
                blue1 = Scale8( blue1, brightness );
           } 
        else {
            red1 = 0;
            green1 = 0;
            blue1 = 0;
           }
       }
    crgb.red = red1;
    crgb.green = green1;
    crgb.blue = blue1;
    return crgb;
 }

//*************************************************************************************************
// Функций масштабирования значения
//-------------------------------------------------------------------------------------------------
// uint8_t i     - исходное значение 
// uint8_t scale - величина масштабирования
//*************************************************************************************************
static uint8_t Scale8( uint8_t i, uint8_t scale ) {

    return ( ( (uint16_t)i ) * ( (uint16_t)( scale ) + 1 ) ) >> 8;
 }

//*************************************************************************************************
// Функция выполняет обработку результата БПФ в отдельный массив
//-------------------------------------------------------------------------------------------------
// uint16_t *size - указатель на размер массива обработанных данных
// return         - указатель на обработанные данные
//*************************************************************************************************
static uint16_t *FFTDataCalc( uint16_t *size ) {

    uint8_t i;
    uint16_t size_len, *ptr;
    uint16_t koef, min = UINT16_MAX, max = 0;

    //проверка размера данных БПФ
    ptr = GetADCData( DATA_FREQUECY, &size_len );
    if ( size_len != SIZE_ARRAY( freq_data ) ) {
        *size = 0;
        return NULL;
       }
    //копирование данных БПФ в отдельный массив
    memcpy( (uint8_t *)&freq_data, (uint8_t *)ptr, sizeof( freq_data ) );
    //обнуление уровней частот ниже уровня шумов
    for ( i = 0; i < size_len ; i++ ) {
        if ( freq_data[i] < config.low_linein_spektr && config.type_source == SOURCE_IN ) 
            freq_data[i] = 0;
        if ( freq_data[i] < config.low_mic_spektr && config.type_source == SOURCE_MIC ) 
            freq_data[i] = 0;
       }
    //расчет минимального и максимального значения
    for ( i = 0; i < SIZE_ARRAY( freq_data ); i++ ) {
        if ( freq_data[i] > max )
            max = freq_data[i];
        if ( freq_data[i] && freq_data[i] < min )
            min = freq_data[i];
       }
    //нормирование по рассчитываемому коэффициенту
    koef = max / min;
    for ( i = 0; i < SIZE_ARRAY( freq_data ); i++ )
        freq_data[i] /= koef;
    //БИХ фильтр (рекурсивный фильтр с бесконечной импульсной характеристикой) Y(n) = Alfa * Y(n-1) + Beta * X(n), 
    //config.smooth_freq - значение "Alfa", ( 1 - config.smooth_freq ) - значение "Beta"
    for ( i = 0; i < SIZE_ARRAY( freq_data ); i++ ) {
        //фильтрация с изменяемым коэффициентом config.smooth_freq
        freq_data_flt[i] = ( (float)freq_data[i] * config.smooth_freq ) + freq_data_flt[i] * ( 1 - config.smooth_freq );
        //фильтрация с постоянным коэффициентом CFG_AVERAGE_COEFF
        freq_data_avg[i] = ( (float)freq_data[i] * CFG_AVERAGE_COEFF ) + freq_data_avg[i] * ( 1 - CFG_AVERAGE_COEFF );
        freq_data[i] = (uint16_t)freq_data_flt[i];
       }
    *size = SIZE_ARRAY( freq_data );
    return freq_data;
 }

//*************************************************************************************************
// Функция возвращает результат обработки данных БПФ, если вызов выполняется в режимах: 
// "шкала громкости" (градиент), "шкала громкости" (радуга), "цветная подсветка" - предварительно 
// выполняется вызов FFTDataCalc() для обработки результата БПФ. В остальных режимах используются
// уже обработанные данные БПФ
//-------------------------------------------------------------------------------------------------
// uint16_t *size - указатель на размер массива обработанных данных
// return         - указатель на обработанные данные
//*************************************************************************************************
uint16_t *FFTData( uint16_t *size ) {

    uint16_t size_len, *ptr;

    ptr = freq_data;
    *size = SIZE_ARRAY( freq_data );

    //режим "шкала громкости" градиент (1) и радуга (2)
    if ( config.current_mode == MODE_VOLUME_GRADIENT || config.current_mode == MODE_VOLUME_RAINBOW || 
         config.current_mode == MODE_COLOR_LIGHTING || mode_ctrl == CNTRL_MODE_OFF ) {
        ptr = FFTDataCalc( &size_len ); 
        *size = size_len;
       }
    return ptr;
 }

//*************************************************************************************************
// Функция заполняет указанный светодиод по всем линейкам заданным цветом
//-------------------------------------------------------------------------------------------------
// uint8_t index - индекс светодиода 0 - CFG_LED_PER_LINE
// CRGB crgb - код цвета 
//*************************************************************************************************
static void SetColor( uint8_t index, CRGB crgb ) {

    if ( index >= CFG_LED_PER_LINE )
        return;
    color_led[CFG_LED_PER_LINE * RGB_LINE1 + index] = crgb;
    color_led[CFG_LED_PER_LINE * RGB_LINE2 + index] = crgb;
    color_led[CFG_LED_PER_LINE * RGB_LINE3 + index] = crgb;
    color_led[CFG_LED_PER_LINE * RGB_LINE4 + index] = crgb;
    color_led[CFG_LED_PER_LINE * RGB_LINE5 + index] = crgb;
    color_led[CFG_LED_PER_LINE * RGB_LINE6 + index] = crgb;
 }

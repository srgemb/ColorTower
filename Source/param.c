
//*************************************************************************************************
//
// Модуль параметров
// 
//*************************************************************************************************

#include <string.h>
#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>

#include "cmsis_os2.h"
#include "gpio_stm32f10x.h"

#include "uart.h"
#include "param.h"
#include "parse.h"
#include "config.h"
#include "events.h"
#include "message.h"
#include "color_def.h"

//*************************************************************************************************
// Переменные с внешним доступом
//*************************************************************************************************
extern CONFIG config;

//*************************************************************************************************
// Локальные константы
//*************************************************************************************************
#define ALIGNMENT_LEN           25          //длина для выравнивания имени параметра при выводе

//объединение для хранения значений параметра
typedef union {
    uint8_t     u8;
    int8_t      i8;
    float       fl;
    uint16_t    u16;
} Var;

//объединение для хранения указателей на переменую параметра
typedef union {
    uint8_t     *u8;
    int8_t      *i8;
    float       *fl;
    uint16_t    *u16;
} PtrVar;

//структура для хранения набора параметров
typedef struct {
    ParId       id;                         //ID параметра
    char * const name;                      //имя параметра
    ParType     type;                       //тип параметра
    PtrVar      ptr;                        //указатель на переменную
    Var         min;                        //минимальное значение
    Var         def;                        //значение по умолчанию
    Var         max;                        //максимальное значение
    Var         step;                       //шаг изменения значения параметра
 } PARAM;

//массив названий основных режимов
static const MODE_DESCR desc_mode[] = {
    INIT_DESCR( MODE_COLOR_LIGHTING ),      //0 режим "цветная подсветка"
    INIT_DESCR( MODE_VOLUME_GRADIENT ),     //1 режим "шкала громкости" (градиент)
    INIT_DESCR( MODE_VOLUME_RAINBOW ),      //2 режим "шкала громкости" (радуга)
    INIT_DESCR( MODE_COLOR_MUSIC1 ),        //3 режим "цветомузыка" (чередование частот через 1)
    INIT_DESCR( MODE_COLOR_MUSIC2 ),        //4 режим "цветомузыка" (чередование частот через 2)
    INIT_DESCR( MODE_COLOR_MUSIC3 ),        //5 режим "цветомузыка" (чередование частотот 3х3 сегмента)
    INIT_DESCR( MODE_RUNNING_FREQ ),        //6 режим "бегущих частот"
    INIT_DESCR( MODE_STROBOSCOPE3 ),        //7 режим "cтробоскоп" 3 цвета
    INIT_DESCR( MODE_STROBOSCOPE1 ),        //8 режим "cтробоскоп" 1 цвет (4 подрежима)
    INIT_DESCR( MODE_SPECTR_ANALYZER )      //9 режим "анализатор спектра" (4 подрежима)
 };

//массив названий подрежимов для MODE_COLOR_LIGHTING
static const MODE_DESCR desc_color[] = {
    INIT_DESCR( LIGHTING_ONE_COLOR ),       //заполнение выбранным цветом и выбранной насыщенности
    INIT_DESCR( LIGHTING_SEL_COLOR ),       //заполнение одним цветом с последовательным перебором и выбранной насыщенности
    INIT_DESCR( LIGHTING_RAINBOW )          //заполнение последовательным цветом палитры радуги
 };

//массив названий диапазонов частот
static const MODE_DESCR desc_freq[] = {
    INIT_DESCR( ALL_FREQUENCY ),            //3 частоты
    INIT_DESCR( LOW_FREQUENCY ),            //низкие частоты
    INIT_DESCR( MED_FREQUENCY ),            //средние частоты
    INIT_DESCR( HIGH_FREQUENCY )            //высокие частоты
 };

//массив названий источника сигнала
static const MODE_DESCR desc_src[] = {
    INIT_DESCR( SOURCE_IN ),                //линейный вход
    INIT_DESCR( SOURCE_MIC )                //микрофон
 };

//*************************************************************************************************
// Прототипы локальных функций
//*************************************************************************************************
static int16_t IncrInt( int16_t value, int16_t incr_step, int16_t min, int16_t max );
static float IncrFloat( float value, float incr_step, float min, float max );

//*************************************************************************************************
// Локальные переменные
//*************************************************************************************************
static char buffer[120];

//Набор параметров и допустимые значения
static const PARAM param[] = {
    //ID параметра               имя параметра для вывода   тип параметра       указатель на переменную параметра           минимальное значение            значение по умолчанию            максимальное значение            шаг изменения значения
    { .id = PAR_TYPE_SOURCE,     .name = "TYPE_SOURCE",     .type = PAR_UINT8,  .ptr.u8  = (uint8_t *)&config.type_source,  .min.u8  = SOURCE_IN,           .def.u8  = SOURCE_IN,            .max.u8  = SOURCE_MIC,           .step.u8  = 0    },           
    { .id = PAR_CURRENT_MODE,    .name = "CURRENT_MODE",    .type = PAR_UINT8,  .ptr.u8  = (uint8_t *)&config.current_mode, .min.u8  = MODE_COLOR_LIGHTING, .def.u8  = MODE_VOLUME_GRADIENT, .max.u8  = MODE_SPECTR_ANALYZER, .step.u8  = 0    },
    { .id = PAR_FREQ_MODE,       .name = "FREQ_MODE",       .type = PAR_UINT8,  .ptr.u8  = (uint8_t *)&config.freq_mode,    .min.u8  = ALL_FREQUENCY,       .def.u8  = ALL_FREQUENCY,        .max.u8  = HIGH_FREQUENCY,       .step.u8  = 0    },
    { .id = PAR_LIGHT_MODE,      .name = "LIGHT_MODE",      .type = PAR_UINT8,  .ptr.u8  = (uint8_t *)&config.light_mode,   .min.u8  = LIGHTING_ONE_COLOR,  .def.u8  = LIGHTING_ONE_COLOR,   .max.u8  = LIGHTING_RAINBOW,     .step.u8  = 0    },
    { .id = PAR_EMPTY_BRIGHT,    .name = "EMPTY_BRIGHT",    .type = PAR_UINT8,  .ptr.u8  = &config.empty_bright,            .min.u8  = MIN_BRIGHT,          .def.u8  = 5,                    .max.u8  = MAX_BRIGHT,           .step.u8  = 5    },
    { .id = PAR_STROBE_SMOOTH,   .name = "STROBE_SMOOTH",   .type = PAR_UINT8,  .ptr.u8  = &config.strobe_smooth,           .min.u8  = 16,                  .def.u8  = 128,                  .max.u8  = 255,                  .step.u8  = 16   },
    { .id = PAR_LIGHT_SAT,       .name = "LIGHT_SAT",       .type = PAR_UINT8,  .ptr.u8  = &config.light_sat,               .min.u8  = MIN_SATURATION,      .def.u8  = 255,                  .max.u8  = MAX_SATURATION,       .step.u8  = 16   },
    { .id = PAR_COLOR_SPEED,     .name = "COLOR_SPEED",     .type = PAR_UINT8,  .ptr.u8  = &config.color_speed,             .min.u8  = 10,                  .def.u8  = 100,                  .max.u8  = 255,                  .step.u8  = 10   },
    { .id = PAR_LIGHT_COLOR,     .name = "LIGHT_COLOR",     .type = PAR_UINT8,  .ptr.u8  = &config.light_color,             .min.u8  = MIN_COLOR,           .def.u8  = 40,                   .max.u8  = MAX_COLOR,            .step.u8  = 5    },
    { .id = PAR_RAINBOW_PERIOD,  .name = "RAINBOW_PERIOD",  .type = PAR_INT8,   .ptr.i8  = &config.rainbow_period,          .min.i8  = -20,                 .def.i8  = -3,                   .max.i8  = 20,                   .step.i8  = 1    },
    { .id = PAR_RAINBOW_STEP,    .name = "RAINBOW_STEP",    .type = PAR_FLOAT,  .ptr.fl  = &config.rainbow_step,            .min.fl  = 0.5,                 .def.fl  = 14.0,                 .max.fl  = 20.0,                 .step.fl  = 0.5  },
    { .id = PAR_RAINBOW_STEP2,   .name = "RAINBOW_STEP2",   .type = PAR_FLOAT,  .ptr.fl  = &config.rainbow_step2,           .min.fl  = 0.5,                 .def.fl  = 9.0,                  .max.fl  = 10.0,                 .step.fl  = 0.5  },
    { .id = PAR_COEF_THRESHOLD,  .name = "COEF_THRESHOLD",  .type = PAR_FLOAT,  .ptr.fl  = &config.coef_threshold,          .min.fl  = 0,                   .def.fl  = 4.0,                  .max.fl  = 5.0,                  .step.fl  = 0.1  },
    { .id = PAR_COEF_THRSH_STB,  .name = "COEF_THRSH_STB",  .type = PAR_FLOAT,  .ptr.fl  = &config.coef_thrsh_stb,          .min.fl  = 0,                   .def.fl  = 2.0,                  .max.fl  = 5.0,                  .step.fl  = 0.1  },
    { .id = PAR_SMOOTH,          .name = "SMOOTH",          .type = PAR_FLOAT,  .ptr.fl  = &config.smooth,                  .min.fl  = 0.05,                .def.fl  = 0.3,                  .max.fl  = 1.0,                  .step.fl  = 0.05 },
    { .id = PAR_SMOOTH_FREQ,     .name = "SMOOTH_FREQ",     .type = PAR_FLOAT,  .ptr.fl  = &config.smooth_freq,             .min.fl  = 0.05,                .def.fl  = 0.8,                  .max.fl  = 1.0,                  .step.fl  = 0.05 },
    { .id = PAR_RUNNING_SPEED,   .name = "RUNNING_SPEED",   .type = PAR_UINT8,  .ptr.u8  = &config.running_speed,           .min.u8  = 10,                  .def.u8  = 20,                   .max.u8  = 100,                  .step.u8  = 5    },
    { .id = PAR_LOW_LINE_SPEKTR, .name = "LOW_LINE_SPEKTR", .type = PAR_UINT16, .ptr.u16 = &config.low_linein_spektr,       .min.u16 = 0,                   .def.u16 = 38,                   .max.u16 = INT16_MAX,            .step.u16 = 0    },
    { .id = PAR_LOW_MIC_LEVEL,   .name = "LOW_MIC_LEVEL",   .type = PAR_UINT16, .ptr.u16 = &config.low_mic_level,           .min.u16 = 0,                   .def.u16 = 83,                   .max.u16 = INT16_MAX,            .step.u16 = 0    },
    { .id = PAR_LOW_MIC_SPEKTR,  .name = "LOW_MIC_SPEKTR",  .type = PAR_UINT16, .ptr.u16 = &config.low_mic_spektr,          .min.u16 = 0,                   .def.u16 = 690,                  .max.u16 = INT16_MAX,            .step.u16 = 0    }
 };

//*************************************************************************************************
// Функция изменяет значение параметра
//-------------------------------------------------------------------------------------------------
// ParId id       - ID параметра
// VarChange type - уменьшение/увеличение значения параметра
//*************************************************************************************************
void ParamChange( ParId id, ParChange type ) {

    uint8_t i;
    
    for ( i = 0; i < PAR_END; i++ ) {
        if ( id != param[i].id )
            continue;
        if ( type == PAR_DEC ) {
            if ( param[i].type == PAR_INT8 )
                *param[i].ptr.i8 = IncrInt( *param[i].ptr.i8, param[i].step.i8 * -1, param[i].min.i8, param[i].max.i8 );
            else if ( param[i].type == PAR_UINT8 )
                *param[i].ptr.u8 = IncrInt( *param[i].ptr.u8, param[i].step.u8 * -1, param[i].min.u8, param[i].max.u8 );
            else if ( param[i].type == PAR_UINT16 )
                *param[i].ptr.u16 = IncrInt( *param[i].ptr.u16, param[i].step.u16 * -1, param[i].min.u16, param[i].max.u16 );
            else if ( param[i].type == PAR_FLOAT )
                *param[i].ptr.fl = IncrFloat( *param[i].ptr.fl, param[i].step.fl * -1, param[i].min.fl, param[i].max.fl );
           }
        if ( type == PAR_INC ) {
            if ( param[i].type == PAR_INT8 )
                *param[i].ptr.i8 = IncrInt( *param[i].ptr.i8, param[i].step.i8, param[i].min.i8, param[i].max.i8 );
            else if ( param[i].type == PAR_UINT8 )
                *param[i].ptr.u8 = IncrInt( *param[i].ptr.u8, param[i].step.u8, param[i].min.u8, param[i].max.u8 );
            else if ( param[i].type == PAR_UINT16 )
                *param[i].ptr.u16 = IncrInt( *param[i].ptr.u16, param[i].step.u16, param[i].min.u16, param[i].max.u16 );
            else if ( param[i].type == PAR_FLOAT )
                *param[i].ptr.fl = IncrFloat( *param[i].ptr.fl, param[i].step.fl, param[i].min.fl, param[i].max.fl );
           }
       }
 }

//*************************************************************************************************
// Функция проверяет и если надо задает новое значение, так чтобы оно была в 
// области допустимых значений, заданной параметрами
//-------------------------------------------------------------------------------------------------
// int16_t value     - проверяемое значение 
// int16_t incr_step - шаг приращения 
// int16_t min       - минимальное значение
// int16_t max       - максимальное значение
//*************************************************************************************************
static int16_t IncrInt( int16_t value, int16_t incr_step, int16_t min, int16_t max ) {

    int16_t val;

    val = value + incr_step;
    if ( val < min ) {
        osEventFlagsSet( beep_event, EVN_BEEP_LONG1 );
        return min;
       }
    if ( val > max ) {
        osEventFlagsSet( beep_event, EVN_BEEP_LONG1 );
        return max;
       }
    return val;
 }

//*************************************************************************************************
// Функция проверяет и если надо задает новое значение, так чтобы оно была в 
// области допустимых значений, заданной параметрами
//-------------------------------------------------------------------------------------------------
// float value     - проверяемое значение 
// float incr_step - шаг приращения 
// float min       - минимальное значение
// float max       - максимальное значение
//*************************************************************************************************
static float IncrFloat( float value, float incr_step, float min, float max ) {

    float val;

    val = value + incr_step;
    if ( val < min ) {
        osEventFlagsSet( beep_event, EVN_BEEP_LONG1 );
        return min;
       }
    if ( val > max ) {
        osEventFlagsSet( beep_event, EVN_BEEP_LONG1 );
        return max;
       }
    return val;
 }

//*************************************************************************************************
// Функция выполняет проверку текущих значений всех параметров на допусимые значения
// Если значение находятся за пределами - выполняется установка значения по умолчанию
//*************************************************************************************************
void ParamCheck( void ) {

    uint8_t i;
    
    for ( i = 0; i < PAR_END; i++ ) {
        if ( param[i].type == PAR_INT8 && ( *param[i].ptr.i8 < param[i].min.i8 || *param[i].ptr.i8 > param[i].max.i8 ) )
            *param[i].ptr.i8 = param[i].def.i8;
        else if ( param[i].type == PAR_UINT8 && ( *param[i].ptr.u8 < param[i].min.u8 || *param[i].ptr.u8 > param[i].max.u8 ) )
            *param[i].ptr.u8 = param[i].def.u8;
        else if ( param[i].type == PAR_UINT16 && ( *param[i].ptr.u16 < param[i].min.u16 || *param[i].ptr.u16 > param[i].max.u16 ) )
            *param[i].ptr.u16 = param[i].def.u16;
        else if ( param[i].type == PAR_FLOAT && ( *param[i].ptr.fl < param[i].min.fl || *param[i].ptr.fl > param[i].max.fl ) )
            *param[i].ptr.fl = param[i].def.fl;
       }
 }

//*************************************************************************************************
// Функция выполняет установка значений параметров по умолчанию
//*************************************************************************************************
void ParamDefault( void ) {

    uint8_t i;
    
    for ( i = 0; i < PAR_END; i++ ) {
        if ( param[i].type == PAR_INT8 )
            *param[i].ptr.i8 = param[i].def.i8;
        else if ( param[i].type == PAR_UINT8 )
            *param[i].ptr.u8 = param[i].def.u8;
        else if ( param[i].type == PAR_UINT16 )
            *param[i].ptr.u16 = param[i].def.u16;
        else if ( param[i].type == PAR_FLOAT )
            *param[i].ptr.fl = param[i].def.fl;
       }
 }

//*************************************************************************************************
// Функция выводит значения параметра(ов)
//-------------------------------------------------------------------------------------------------
// ParId id - ID параметра или PAR_ALL - все параметры
//*************************************************************************************************
void ParamView( ParId id ) {

    char *str;
    uint8_t i, srch, add;
    
    for ( i = 0; i < PAR_END; i++ ) {
        if ( id == PAR_ALL )
            srch = i;   //вывод значений всех параметров
        else srch = id; //вывод значения одного параметра
        if ( srch != param[i].id )
            continue;
        str = buffer;
        memset( buffer, 0x00, sizeof( buffer ) );
        str += sprintf( str, "%s ", param[i].name );
        //выравнивание строки символами "." до длины ALIGNMENT_LEN
        add = ALIGNMENT_LEN - strlen( buffer );
        memset( str, '.', add );
        str += add;
        str += sprintf( str, " " );
        //вывод значения параметра
        if ( param[i].type == PAR_INT8 )
            str += sprintf( str, "%5d", *param[i].ptr.i8 );
        else if ( param[i].type == PAR_UINT8 )
            str += sprintf( str, "%5u", *param[i].ptr.u8 );
        else if ( param[i].type == PAR_UINT16 )
            str += sprintf( str, "%5u", *param[i].ptr.u16 );
        else if ( param[i].type == PAR_FLOAT )
            str += sprintf( str, "%5.2f", *param[i].ptr.fl );
        //вывод дополнительного значения параметра
        if ( i == PAR_TYPE_SOURCE )
            str += sprintf( str, " %s", desc_src[config.type_source].name );
        if ( i == PAR_CURRENT_MODE )
            str += sprintf( str, " %s", desc_mode[config.current_mode].name );
        if ( i == PAR_FREQ_MODE )
            str += sprintf( str, " %s", desc_freq[config.freq_mode].name );
        if ( i == PAR_LIGHT_MODE )
            str += sprintf( str, " %s", desc_color[config.light_mode].name );
        str += sprintf( str, "\r\n" );
        UartSendStr( buffer );
       }
 }

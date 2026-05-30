
#ifndef __AUDIO_H
#define __AUDIO_H

#include <stdint.h>
#include <stdbool.h>

#include "ports.h"
#include "check.h"
#include "gpio_stm32f10x.h"

#define AU_DEBUG_CHECK      0               //включить макросы сигналов контроля
                                            //семплирования и вывода данных в WS2812

#define WS_DEBUG_CHECK      0               //включить макросы сигналов контроля 
                                            //работы WS2812Show()

//ID типа источника аудиосигнала
typedef enum {
    SOURCE_IN,                              //линейный вход аудио
    SOURCE_MIC                              //микрофонный вход аудио
 } TypeSource;

//ID типа источника
typedef enum {
    AUDIO_LEFT,                             //аудио левый канал
    AUDIO_RIGHT,                            //аудио правый канал
    AUDIO_FREQ,                             //аудио для режима с частотами
 } TypeAudio;

//ID типа данных
typedef enum {
    DATA_ADC,                               //исходные данные ADC
    DATA_SAMPLE,                            //данные семплирования
    DATA_FREQUECY                           //данные БПФ (амплитуды частот)
 } TypeData;

#if AU_DEBUG_CHECK == 1 && defined( FW_DEBUG )
#define AU_PIN_SET( arg )       PinSet( arg );
#define AU_PIN_CLR( arg )       PinClr( arg );
#define AU_PIN_SWITCH( arg )    PinSwitch( arg );
#else
#define AU_PIN_SET( arg )       ;
#define AU_PIN_CLR( arg )       ;
#define AU_PIN_SWITCH( arg )    ;
#endif

#if WS_DEBUG_CHECK == 1 && defined( FW_DEBUG )
#define WS_PIN_SET( arg )       PinSet( arg );
#define WS_PIN_CLR( arg )       PinClr( arg );
#define WS_PIN_SWITCH( arg )    PinSwitch( arg );
#else
#define WS_PIN_SET( arg )       ;
#define WS_PIN_CLR( arg )       ;
#define WS_PIN_SWITCH( arg )    ;
#endif

//*************************************************************************************************
// Функции управления
//*************************************************************************************************
void AudioInit( void );
uint16_t GetAudio( TypeSource src, TypeAudio type );
uint16_t *GetADCData( TypeData type, uint16_t *size );

#endif 

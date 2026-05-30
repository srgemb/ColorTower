
#ifndef __WS2812_H
#define __WS2812_H

#include <stdint.h>
#include <stdbool.h>

#include "gpio_stm32f10x.h"

#define CFG_LED_PER_LINE        33          //кол-во светодиодов в линейке

#define CFG_LINE_COUNT          6           //кол-во линеек светодиодов

#define CFG_LED_TOTAL_CNT       ( CFG_LED_PER_LINE * CFG_LINE_COUNT ) //общее кол-во светодиодов

#define CFG_BIT_PER_COLOR       8           //кол-во бит на один цвет

//размер буфера DMA PWM для одной линейки + 2 виртуальных диода для формирования сигнала сброса
#define SIZE_DMA_BUFF           ( CFG_LED_PER_LINE + 2 )

//размер буфера DMA PWM в байтах для одной линейки + 2 диода для формирования сигнала сброса
#define SIZE_DMA_BUFF_BYTE      ( SIZE_DMA_BUFF * CFG_BIT_PER_COLOR * 3 )

#define PWM_CHANEL_1            ( 1 << 0 )  //признак включенного PWM канала 1
#define PWM_CHANEL_2            ( 1 << 1 )  //признак включенного PWM канала 2
#define PWM_CHANEL_3            ( 1 << 2 )  //признак включенного PWM канала 3
#define PWM_CHANEL_4            ( 1 << 3 )  //признак включенного PWM канала 4
#define PWM_CHANEL_5            ( 1 << 4 )  //признак включенного PWM канала 5
#define PWM_CHANEL_6            ( 1 << 5 )  //признак включенного PWM канала 6

#define PWM_CHANEL_ALL          ( PWM_CHANEL_1 | PWM_CHANEL_2 | PWM_CHANEL_3 | \
                                  PWM_CHANEL_4 | PWM_CHANEL_5 | PWM_CHANEL_6 )  //включены все каналы

//ID RGB ленты
typedef enum {
    RGB_LINE1,
    RGB_LINE2,
    RGB_LINE3,
    RGB_LINE4,
    RGB_LINE5,
    RGB_LINE6 
 } RGBLine;

#pragma pack( push, 1 )

//структура для хранения цвета одного светодиода
typedef struct {
    uint8_t red;
    uint8_t green;
    uint8_t blue;
 } LRGB;

//структура для хранения PWM данных одного светодиода
typedef struct {
    uint8_t green[CFG_BIT_PER_COLOR];
    uint8_t red[CFG_BIT_PER_COLOR];
    uint8_t blue[CFG_BIT_PER_COLOR];
 } PWM_GRB;

#pragma pack( pop )

//*************************************************************************************************
// Функции управления
//*************************************************************************************************
void WS2812Init( void );
void WS2812Lock( void );
void WS2812UnLock( void );
void WS2812Show( LRGB *rgb );
void WS2812Brightness( uint8_t level );

#endif 

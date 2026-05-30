
#ifndef __COLOR_H
#define __COLOR_H

#include <stdint.h>
#include <stdbool.h>

#include "ports.h"
#include "gpio_stm32f10x.h"

//ID режимов
typedef enum {                              
    MODE_COLOR_LIGHTING,                    //0 режим "цветная подсветка"
    MODE_VOLUME_GRADIENT,                   //1 режим "шкала громкости" (градиент)
    MODE_VOLUME_RAINBOW,                    //2 режим "шкала громкости" (радуга)
    MODE_COLOR_MUSIC1,                      //3 режим "цветомузыка" (чередование частот через 1)
    MODE_COLOR_MUSIC2,                      //4 режим "цветомузыка" (чередование частот через 2)
    MODE_COLOR_MUSIC3,                      //5 режим "цветомузыка" (чередование частотот 3х3 сегмента)
    MODE_RUNNING_FREQ,                      //6 режим "бегущих частот"
    MODE_STROBOSCOPE3,                      //7 режим "cтробоскоп" 3 цвета
    MODE_STROBOSCOPE1,                      //8 режим "cтробоскоп" 1 цвет (4 подрежима)
    MODE_SPECTR_ANALYZER                    //9 режим "анализатор спектра" (4 подрежима)
} ModeType;

//ID частотных диапазонов
typedef enum {                              
    ALL_FREQUENCY,                          //3 частоты
    LOW_FREQUENCY,                          //низкие частоты
    MED_FREQUENCY,                          //средние частоты
    HIGH_FREQUENCY,                         //высокие частоты
    END_FREQUENCY                           //конец списка
 } RangeFreq;

//ID режимов подсветки
typedef enum {                              
    LIGHTING_ONE_COLOR,                     //заполнение выбранным цветом и выбранной насыщенности
    LIGHTING_SEL_COLOR,                     //заполнение одним цветом с последовательным перебором и выбранной насыщенности
    LIGHTING_RAINBOW,                       //заполнение последовательным цветом палитры радуги
    LIGHTING_END                            //конец списка
} ModeLighting;

//Cтруктура цветов для одного светодиода
typedef struct {
    uint8_t red;
    uint8_t green;
    uint8_t blue;
 } CRGB;

//Структура для определения палитры цветов
typedef struct {
    CRGB c00; CRGB c01; CRGB c02; CRGB c03;
    CRGB c04; CRGB c05; CRGB c06; CRGB c07;
    CRGB c08; CRGB c09; CRGB c10; CRGB c11;
    CRGB c12; CRGB c13; CRGB c14; CRGB c15;
 } CRGBPalette16;

//*************************************************************************************************
// Функции управления
//*************************************************************************************************
void ColorInit( void );
bool ColorMode( uint8_t key );
uint16_t *FFTData( uint16_t *size );
int16_t MapInt( int16_t value, int16_t in_min, int16_t in_max, int16_t out_min, int16_t out_max );

#endif 

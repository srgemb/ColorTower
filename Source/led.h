
#ifndef __LED_H
#define __LED_H

#include <stdint.h>
#include <stdbool.h>

#include "ports.h"
#include "audio.h"

//ID отображения режимов
typedef enum {
    MODE_DIGIT1,                            //вывод номера режима
    MODE_DIGIT2,                            //вывод номера режима и подрежима выбора частоты
    MODE_DIGIT3                             //вывод номера режима и подрежима
 } ModeLed;

//*************************************************************************************************
// Функции управления
//*************************************************************************************************
void LedInit( void );
void LedSource( TypeSource src );
void PinSetCS( void );
void PinClrCS( void );
void LedClear( void );
void LedData( uint8_t *ptr );
void LedChar( uint8_t ch, uint8_t sub, ModeLed mode );
void LedBarChart( uint8_t *bar );

#endif


#ifndef __VT100_H
#define __VT100_H

#include <stdint.h>
#include <stdbool.h>

#define VT100_ATTR_OFF      0               //выключение курсора
#define VT100_BOLD          1               //вкл жирный шрифт
#define VT100_USCORE        4               //вкл подчеркивание
#define VT100_BLINK         5               //вкл мигание курсора
#define VT100_REVERSE       7               //вкл инверсное отображение
#define VT100_BOLD_OFF      21              //выкл жирный шрифт
#define VT100_USCORE_OFF    24              //выкл подчеркивание
#define VT100_BLINK_OFF     25              //выкл мигание курсора
#define VT100_REVERSE_OFF   27              //выкл инверсное отображение

//*************************************************************************************************
//Функции управления
//*************************************************************************************************
void VT100Init( void );
void VT100ClearScreen( void );
void VT100SetAttr( uint8_t attr );
void VT100SetCursorMode( uint8_t visible );
void VT100SetCursorPos( uint8_t line, uint8_t col );

#endif


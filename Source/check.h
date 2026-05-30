
#ifndef __CHECK_H
#define __CHECK_H

#include <stdint.h>
#include <stdbool.h>

#include "ports.h"
#include "gpio_stm32f10x.h"

//ID контрольных выходов
typedef enum {
    PIN_CHK1,                               //GPIOC, PIN_7
    PIN_CHK2,                               //GPIOC, PIN_8
    PIN_CHK3,                               //GPIOC, PIN_9
    PIN_CHK4                                //GPIOA, PIN_8
 } CheckId;

//*************************************************************************************************
// Функции управления
//*************************************************************************************************
void CheckInit( void );
void PinSwitch( CheckId id );
void PinSet( CheckId id );
void PinClr( CheckId id );

#endif 

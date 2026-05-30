
#ifndef __FFT_H
#define __FFT_H

#include <stdint.h>
#include <stdbool.h>

#include "ports.h"
#include "gpio_stm32f10x.h"

#define FFT_CNT_SAMPLES         64                      //кол-выборок для анализа БПФ
#define FFT_RES_SAMPLES         ( FFT_CNT_SAMPLES / 2 ) //кол-во результатов анализа БПФ

//*************************************************************************************************
// Функции управления
//*************************************************************************************************
void FFTInit( void );
uint16_t *FFTCalc( float *ptr_data );

#endif 

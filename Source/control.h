
#ifndef __CONTROL_H
#define __CONTROL_H

#include <stdint.h>
#include <stdbool.h>

//ID режима вывода отладочных данных
typedef enum {
    TEST_OFF,                               //выкл вывод отладочной информации
    TEST_VOL,                               //вывод уровней сигнала в виде горизонтальной гистограммы
    TEST_MAX,                               //вывод максимумов уровней амплитуд сигналов
    TEST_FFT,                               //вывод уровней амплитуд исходных сигналов для БПФ 
                                            //и вывод уровней амплитуд БПФ
    TEST_CHART                              //вывод амплитуд частот в виде горизонтальной гистограммы
 } ModeTest;

//ID выкл/выкл контроллера
typedef enum {
    POWER_OFF,                              //выключение контроллера
    POWER_ON                                //включение контроллера
 } ModePower;

//ID наличия аудиосигнала
typedef enum {
    AUDIO_OFF,                              //аудиосигнал отсутствует
    AUDIO_ON                                //есть аудиосигнал
 } AudioSignal;

//режимы управления (состояния)
typedef enum {
    CNTRL_MODE_OFF,                         //контроллер выключен
    CNTRL_MODE_ON,                          //контроллер включен
    CNTRL_MODE_VIEW,                        //отображение текущего режима контроллера
    CNTRL_MODE_SOURCE,                      //отображение текущего источника сигнала
    CNTRL_MODE_CHART,                       //отображение АЧХ чигнала
    CNTRL_MODE_SQUARE,                      //отображение динамического квадрата (во время паузы)
    CNTRL_MODE_NOISE                        //режим измерения шумов
 } ModeCntrl;

typedef enum {
    SQR_ANIMATION_OFF,                      //выкл анимацию квадрата
    SQR_ANIMATION_ON,                       //вкл анимацию квадрата
    SQR_ANIMATION_NEXT                      //следующий шаг анимации квадрата
 } SquareAnimation;

//*************************************************************************************************
// Функции управления
//*************************************************************************************************
void ControlInit( void );
void SetMode( ModeCntrl mode );
void Audio( AudioSignal mode );

#endif

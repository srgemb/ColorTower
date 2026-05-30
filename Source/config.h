
#ifndef __CONFIG_H
#define __CONFIG_H

#include <stdint.h>
#include <stdbool.h>

#include "stm32f10x.h"

#include "audio.h"
#include "parse.h"
#include "color.h"

#define FLASH_DATA_ADDRESS      0x0803F800  //адрес для хранения параметров
                                            //последняя 127 страница во FLASH (2Kb)

#define FLASH_DATA_SIZE         256         //размер блока во FLASH памяти для 
                                            //хранения структуры CONFIG

//маски ошибок источника ошибки при работе с FLASH памятью
#define ERR_FLASH_UNLOCK        0x0010      //разблокировка памяти
#define ERR_FLASH_ERASE         0x0020      //стирание FLASH
#define ERR_FLASH_PROGRAMM      0x0040      //сохранение параметров
#define ERR_FLASH_LOCK          0x0080      //блокировка памяти
#define ERR_DEFAULT             0x0100      //ошибка контрольной суммы при чтении параметров

//ID режимов сохранения параметров
typedef enum {
    SAVE_CLEAR,                             //запись без значений параметров (очистка FLASH)
    SAVE_DATA                               //запись значений параметров
 } TypeSave;

#pragma pack( push, 1 )

//*************************************************************************************************
// Структура хранения параметров уст-ва
//*************************************************************************************************
typedef struct {
    TypeSource   type_source;               //источник сигнала: линейный вход/микрофон
    ModeType     current_mode;              //текущий режим
    RangeFreq    freq_mode;                 //подрежим: 3 частоты/низкие/средние/высокие
    uint8_t      empty_bright;              //уровень яркости при отсутствии сигнала
    uint8_t      strobe_smooth;             //режим "cтробоскоп" плавность вкл/выкл (шаг изменения яркости)
    ModeLighting light_mode;                //режим "цветная подсветка" подрежим: один цвет, перебор цвета, цвет из палитры радуги
    uint8_t      light_sat;                 //режим "цветная подсветка" насыщенность
    uint8_t      color_speed;               //режим "цветная подсветка" скорость смены цвета
    uint8_t      light_color;               //режим "цветная подсветка" начальный цвет подсветки
    int8_t       rainbow_period;            //режим "цветная подсветка" шаг цвета радуги
    float        rainbow_step;              //режим "шкала громкости" (радуга) шаг изменения цвета радуги
    float        rainbow_step2;             //режим "цветная подсветка" шаг цвета радуги
    float        coef_threshold;            //коэффициент порога для формирования "вспышки" цвета
    float        coef_thrsh_stb;            //коэффициент порога для формирования "вспышки" цвета (для режима стробоскоп)
    float        smooth;                    //коэффициент "Alfa" БИХ фильтра уровня сигнала (плавности анимации VU)
    float        smooth_freq;               //коэффициент "Alfa" БИХ фильтра в разрезе частот (плавности анимации частоты)
    uint8_t      running_speed;             //режим "бегущих частот" скорости переключения
    uint16_t     low_linein_spektr;         //нижний порог шумов спектра линейного входа
    uint16_t     low_mic_level;             //нижний порог шумов уровня сигнала микрофона
    uint16_t     low_mic_spektr;            //нижний порог шумов спектра микрофона
 } CONFIG;

//структура чтения/записи параметров из/в FLASH памяти
typedef struct {
    uint8_t  data[FLASH_DATA_SIZE - sizeof( uint16_t )];
    uint16_t crc;
 } FLASH_DATA;

#pragma pack( pop )

//*************************************************************************************************
// Прототипы функций
//*************************************************************************************************
uint16_t ConfigInit( void );
uint16_t ConfigSave( TypeSave type );
uint16_t ConfigSaveDef( void );
uint16_t FlashStatus( void );
char *FlashDescErr( uint16_t error );

#endif

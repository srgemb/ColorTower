
#ifndef __COLOR_DEF_H
#define __COLOR_DEF_H

#define TIME_CYCLE_VU        50             //период цикла отрисовки для режимов 
                                            //"шкала громкости" градиент и радуга (ms)

#define TIME_CYCLE_LIGHT     20             //период цикла отрисовки для режима "цветная подсветка" (ms)

#define TIME_CYCLE           20             //период цикла отрисовки для остальных режимов (ms)

#define TIME_CYCLE_LEVEL     50             //период цикла расчета уровня входного сигнала (ms)

#define RAINBOW_LOOP          3             //кол-во периодов для смены шага цвета радуги в 
                                            //режиме "шкала громкости" (радуга)

#define MAX_LEVEL           300             //максимальное возможное значение уровня сигнала

#define COUNT_CHANGE_SEG     50             //интервал переключения сегментов

//коэффициент перевода значения уровня сигнала в цвет палитры
#define LEVEL_COLOR         ( MAX_COLOR / CFG_LED_PER_LINE )


#define CFG_SMOOTH_STEP      20             //шаг уменьшения яркости в режиме цветомузыки

#define CFG_EMPTY_COLOR     HUE_PURPLE      //цвет "не горящих" светодиодов, будет чёрный, если яркость 0

#define CFG_LOW_COLOR       HUE_RED         //цвет низких частот
#define CFG_MED_COLOR       HUE_GREEN       //цвет средних частот
#define CFG_HIGH_COLOR      HUE_BLUE        //цвет высоких частот

#define CFG_STROBE_COLOR    HUE_YELLOW      //цвет стробоскопа
#define CFG_STROBE_SAT      0               //насыщенность, если 0 - цвет будет БЕЛЫЙ при любом цвете (0 - 255)

#define CFG_AVERAGE_COEFF   0.05            //коэффициент фильтра БИХ для расчета среднего значения амплитуд частот

#define CFG_PASS_LEVEL_ADD   10             //величина к нижнему порогу (режим VU)
#define CFG_PASS_FREQ_ADD    10             //величина к нижнему порогу (режим частот)

#define CFG_MAX_COEF        0.5             //режим "шкала громкости" коэффициент громкости

#define CFG_LEVEL_MIN         2             //минимальный уровень порога аудиосигнала

#define MIN_COLOR             0             //минимальный цвет
#define MAX_COLOR           255             //максимальный цвет

#define MIN_HUE               0             //минимальный оттенок
#define MAX_HUE             359             //максимальный оттенок

#define MIN_BRIGHT            0             //минимальная яркость
#define MAX_BRIGHT          255             //максимальная яркость
#define MAX_BRIGHT_SCALING  150             //максимальная яркость для масштабирования

#define MIN_SATURATION        0             //максимальная насыщенность
#define MAX_SATURATION      255             //максимальная насыщенность

#define MAX_LEVEL_LOW       100             //верхний порог уровня для низких частот
#define MAX_LEVEL_MED        60             //верхний порог уровня для средних частот
#define MAX_LEVEL_HIGH       20             //верхний порог уровня для высоких частот

//смещения сегментов RGB ленты
#define RGB_SEGMENT1        0
#define RGB_SEGMENT2        ( CFG_LED_PER_LINE / 3 )
#define RGB_SEGMENT3        ( CFG_LED_PER_LINE / 3 * 2 )

//Предопределенные значения оттенков для объектов HSV
typedef enum {
    HUE_RED     = 0,       
    HUE_ORANGE  = 32,   
    HUE_YELLOW  = 64,   
    HUE_GREEN   = 96,    
    HUE_AQUA    = 128,    
    HUE_BLUE    = 160,    
    HUE_PURPLE  = 192,  
    HUE_PINK    = 224     
} HSVHue;

//ID частоты
typedef enum {                              
    LOW_FREQ,                               //низкие частоты
    MED_FREQ,                               //средние частоты
    HIGH_FREQ                               //высокие частоты
 } FreqIndex;

//Параметры интерполяции цвета для палитры
typedef enum {
    NOBLEND            = 0,                 //Нет интерполяции между элементами палитры
    BLEND              = 1,                 //Наследие
    LINEARBLEND        = 1,                 //Линейная интерполяция между элементами палитры, с переход от конца к началу
    LINEARBLEND_NOWRAP = 2                  //Линейная интерполяция между элементами палитры, но без переноса
} TBlendType;

#endif 

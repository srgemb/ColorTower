
//*************************************************************************************************
//
// Модуль управления АЦП и сканирования аудио каналов
//
//*************************************************************************************************

#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <stdbool.h>

#include "cmsis_os2.h"
#include "stm32f10x.h"

#include "gpio_stm32f10x.h"
#include "stm32f10x_adc.h"

#include "ports.h"
#include "parse.h"
#include "events.h"
#include "config.h"
#include "audio.h"
#include "fft.h"

#include "check.h"

//*************************************************************************************************
// Внешние переменные
//*************************************************************************************************
extern CONFIG config;

//*************************************************************************************************
// Переменные с внешним доступом
//*************************************************************************************************
osThreadId_t adc_task = NULL;
osEventFlagsId_t audio_event = NULL;

//*************************************************************************************************
// Локальные константы
//*************************************************************************************************
#define BIX_FILTER_LEVEL    0               //включить БИХ фильтр для уровня сигнала

#define ADC_DATA_SHIFT_LVL  2               //кол-во бит сдвига данных ADC уровня сигнала
#define ADC_DATA_SHIFT_FRQ  2               //кол-во бит сдвига данных ADC АЧХ

//ID аналоговых входов
typedef enum {
    ID_IN_LEFT,                             //аналоговый вход аудио, левый канал
    ID_IN_RIGHT,                            //аналоговый вход аудио, правый канал
    ID_IN_FREQ,                             //аналоговый вход аудио для режима с частотами
    ID_MIC,                                 //аналоговый вход аудио, микрофон
    ID_MIC_FREQ                             //аналоговый вход аудио, микрофон для режима с частотами
 } PinId;

static const GPIO_Config pin_adc[] = {
    { ID_IN_LEFT,  GPIOA, PIN_4, GPIO_IN_ANALOG, GPIO_MODE_INPUT, PIN_INPUT },
    { ID_IN_RIGHT, GPIOA, PIN_5, GPIO_IN_ANALOG, GPIO_MODE_INPUT, PIN_INPUT },
    { ID_IN_FREQ,  GPIOA, PIN_6, GPIO_IN_ANALOG, GPIO_MODE_INPUT, PIN_INPUT },
    { ID_MIC,      GPIOA, PIN_7, GPIO_IN_ANALOG, GPIO_MODE_INPUT, PIN_INPUT },
    { ID_MIC_FREQ, GPIOB, PIN_0, GPIO_IN_ANALOG, GPIO_MODE_INPUT, PIN_INPUT }
 };

//*************************************************************************************************
// Локальные переменные
//*************************************************************************************************
static uint8_t index = 0;
static uint16_t src_data[FFT_CNT_SAMPLES];  //исходные данные ADC для БПФ
static float fft_data[FFT_CNT_SAMPLES];     //данные ADC для БПФ после фильтрации
static uint16_t frq_data[FFT_RES_SAMPLES];  //данные по частотам после БПФ

static uint16_t adc_data[SIZE_ARRAY( pin_adc )] = { 0, };
static float level_mic = 0, level_left = 0, level_right = 0;

//*************************************************************************************************
// Атрибуты объектов RTOS
//*************************************************************************************************
static const osThreadAttr_t task1_attr = {
    .name = "Audio", 
    .stack_size = 736,
    .priority = osPriorityNormal
 };

//*************************************************************************************************
// Прототипы локальных функций
//*************************************************************************************************
static void TaskAudio( void *argument );

#if BIX_FILTER_LEVEL == 1
static void IIR1Order( float *prev, float value );
#endif

//*************************************************************************************************
// Инициализация DMA, ADC
//*************************************************************************************************
void AudioInit( void ) {

    ADC_InitTypeDef adc;
    DMA_InitTypeDef dma;
    TIM_TimeBaseInitTypeDef tim;

    //инициализация входов АЦП
    PinInit( pin_adc, SIZE_ARRAY( pin_adc ) );

    //включаем тактирование TIMER4
    RCC_APB1PeriphClockCmd( RCC_APB1Periph_TIM4, ENABLE );

    //частота (период) таймера - 8.06 kHz, T = 125 us, t = 63 us, частота семплирования - 16.155 kHz
    TIM_TimeBaseStructInit( &tim );
    tim.TIM_CounterMode = TIM_CounterMode_Up;
    tim.TIM_Prescaler = 72 - 1;
    tim.TIM_Period = 62 - 1;
    tim.TIM_RepetitionCounter = 0;
    tim.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit( TIM4, &tim );
    TIM_ClearITPendingBit( TIM4, TIM_IT_Update );
    TIM_ITConfig( TIM4, TIM_IT_Update, ENABLE );
    //настройка прерывания
    NVIC_SetPriority( TIM4_IRQn, 1 );
    NVIC_EnableIRQ( TIM4_IRQn );

    //включаем тактирование DMA
    RCC_AHBPeriphClockCmd( RCC_AHBPeriph_DMA1, ENABLE );

    //настройка канала DMA для ADC (Channel1)
    DMA_DeInit( DMA1_Channel1 );
    dma.DMA_PeripheralBaseAddr = (uint32_t)&ADC1->DR;
    //массив для записи данных
    dma.DMA_MemoryBaseAddr = (uint32_t)&adc_data;
    dma.DMA_DIR = DMA_DIR_PeripheralSRC;
    //кол-во каналов чтания
    dma.DMA_BufferSize         = SIZE_ARRAY( pin_adc );
    dma.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
    dma.DMA_MemoryInc          = DMA_MemoryInc_Enable;
    dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;
    dma.DMA_MemoryDataSize     = DMA_MemoryDataSize_HalfWord;
    //однократное преобразование
    dma.DMA_Mode               = DMA_Mode_Normal;
    dma.DMA_Priority           = DMA_Priority_High;
    dma.DMA_M2M                = DMA_M2M_Disable;
    DMA_Init( DMA1_Channel1, &dma );
    //разрешение прерывания при полной передаче данных
    DMA_ITConfig( DMA1_Channel1, DMA_IT_TC, ENABLE );
    //включаем channel1
    DMA_Cmd( DMA1_Channel1, ENABLE );

    //включаем тактирование DMA
    RCC_APB2PeriphClockCmd( RCC_APB2Periph_ADC1, ENABLE );
    //тактирование ADC = PCLK2/6 (12 kHz)
    RCC_ADCCLKConfig( RCC_PCLK2_Div6 ); 
    
    //инициализация ADC IN4-IN8
    ADC_Cmd( ADC1, DISABLE );
    ADC_DeInit( ADC1 );
    adc.ADC_Mode = ADC_Mode_Independent;
    //работаем с несколькими каналами
    adc.ADC_ScanConvMode = ENABLE;      
    //однократное преобразование
    adc.ADC_ContinuousConvMode = ENABLE;
    adc.ADC_ExternalTrigConv = ADC_ExternalTrigConv_None;
    adc.ADC_DataAlign = ADC_DataAlign_Right;
    //кол-во каналов
    adc.ADC_NbrOfChannel = SIZE_ARRAY( pin_adc );
    ADC_Init( ADC1, &adc );
    ADC_Cmd( ADC1, ENABLE );

    //запуск калибровки ADC
    ADC_ResetCalibration( ADC1 );
    while ( ADC_GetResetCalibrationStatus( ADC1 ) );
    ADC_StartCalibration( ADC1 );
    //ожидание завершения калибровки
    while ( ADC_GetCalibrationStatus( ADC1 ) ) {}    

    //настройка последовательности чтения и времени преобразования
    //общее время преобразования = (период выборки в тактах + 12.5 тактов) * (1/ADCCLK)
    //для частоты преобразования ADC = 12Mhz, время преобразования одного канала = 2.167 мкс
    //2.167 мкс * 5 = 10.835 мкс (фактическре 14.5 мкс)
    ADC_RegularChannelConfig( ADC1, ADC_Channel_4, 1, ADC_SampleTime_13Cycles5 );
    ADC_RegularChannelConfig( ADC1, ADC_Channel_5, 2, ADC_SampleTime_13Cycles5 );
    ADC_RegularChannelConfig( ADC1, ADC_Channel_6, 3, ADC_SampleTime_13Cycles5 );
    ADC_RegularChannelConfig( ADC1, ADC_Channel_7, 4, ADC_SampleTime_13Cycles5 );
    ADC_RegularChannelConfig( ADC1, ADC_Channel_8, 5, ADC_SampleTime_13Cycles5 );

    //вкл прерывание DMA
    NVIC_SetPriority( DMA1_Channel1_IRQn, 2 );
    NVIC_EnableIRQ( DMA1_Channel1_IRQn );

    //очередь событий
    audio_event = osEventFlagsNew( NULL );
    //создаем задачу
    adc_task = osThreadNew( TaskAudio, NULL, &task1_attr );
 }

//*************************************************************************************************
// Задача управления запуском ADC
//*************************************************************************************************
static void TaskAudio( void *argument ) {

    uint8_t i;
    uint16_t *ptr;
    int32_t event;

    osEventFlagsSet( audio_event, EVN_AUDIO_START );
    for ( ;; ) {
        event = osEventFlagsWait( audio_event, EVN_AUDIO_MASK, osFlagsWaitAny, osWaitForever );
        if ( event < 0 )
            continue;
        //запуск семплирования
        if ( event == EVN_AUDIO_START )
            //запуск таймера cемплирования частотного входа
            TIM_Cmd( TIM4, ENABLE );
        //обработка результата семплирования
        if ( event == EVN_AUDIO_START_FFT ) {
            TIM_Cmd( TIM4, DISABLE );
            AU_PIN_SET( PIN_CHK3 ); //начало работы БПФ
            //фильтрация исходных данных
            for ( i = 0; i < FFT_CNT_SAMPLES; i++ )
                fft_data[i] = (float)src_data[i];
                //фильтрацию для БПФ не используем
                //IIR1Order( &fft_data[i], (float)src_data[i] );
            //расчет БПФ
            ptr = FFTCalc( fft_data );
            //фиксация результата БПФ в отдельный массив (интервал сохранение ~5ms)
            for ( i = 0; i < FFT_RES_SAMPLES && ptr != NULL; i++, ptr++ )
                frq_data[i] = *ptr;
            AU_PIN_CLR( PIN_CHK3 ); //расчет БПФ завершен
            #if BIX_FILTER_LEVEL == 1
            //фильтрация уровней сигнала
            IIR1Order( &level_left, (float)( adc_data[ID_IN_LEFT] >> ADC_DATA_SHIFT_LVL ) );
            IIR1Order( &level_right, (float)( adc_data[ID_IN_RIGHT] >> ADC_DATA_SHIFT_LVL ) );
            IIR1Order( &level_mic, (float)( adc_data[ID_MIC] >> ADC_DATA_SHIFT_LVL ) );
            #else
            //без фильтрации уровней сигнала
            level_left  = (float)( adc_data[ID_IN_LEFT] >> ADC_DATA_SHIFT_LVL );
            level_right = (float)( adc_data[ID_IN_RIGHT] >> ADC_DATA_SHIFT_LVL );
            level_mic   = (float)( adc_data[ID_MIC] >> ADC_DATA_SHIFT_LVL );
            #endif
            //запуск передачи данных на RGB ленты
            osEventFlagsSet( rgb_event, EVN_RGB_SHOW );
           }
       }
 }

//*************************************************************************************************
// Обработка прерывания TIMER4 - запуск преобразования ADC
//*************************************************************************************************
void TIM4_IRQHandler( uint32_t events ) {

    NVIC_ClearPendingIRQ( TIM4_IRQn );
    if ( TIM_GetITStatus( TIM4, TIM_FLAG_Update ) == SET ) {
        TIM_ClearFlag( TIM4, TIM_FLAG_Update );

        AU_PIN_SWITCH( PIN_CHK1 ); //запуск ADC/DMA
        AU_PIN_CLR( PIN_CHK2 );    //запуск ADC/DMA

        //запуск преобразование ADC
        ADC_Cmd( ADC1, ENABLE );
        ADC_DMACmd( ADC1, ENABLE );
        //запуск DMA
        DMA_SetCurrDataCounter( DMA1_Channel1, SIZE_ARRAY( pin_adc ) );
        DMA_Cmd( DMA1_Channel1, ENABLE );
        ADC_SoftwareStartConvCmd( ADC1, ENABLE );
       }
 }

//*************************************************************************************************
// Обработка прерывания по завершению передачи данных ADC -> DMA -> Memory
//*************************************************************************************************
void DMA1_Channel1_Event( uint32_t events ) {

    AU_PIN_SWITCH( PIN_CHK2 ); //завершение работы DMA

    NVIC_ClearPendingIRQ( DMA1_Channel1_IRQn );
    //выкл преобразование ADC
    ADC_Cmd( ADC1, DISABLE );
    ADC_DMACmd( ADC1, DISABLE );
    //выкл DMA
    DMA_Cmd( DMA1_Channel1, DISABLE );
    //сброс всех флагов прерываний
    DMA_ClearFlag( DMA1_FLAG_GL1 | DMA1_FLAG_TC1 | DMA1_FLAG_HT1 | DMA1_FLAG_TE1 );

    //сбор данных для БПФ
    if ( config.type_source == SOURCE_IN )
        src_data[index++] = adc_data[ID_IN_FREQ] >> ADC_DATA_SHIFT_FRQ;
    if ( config.type_source == SOURCE_MIC )
        src_data[index++] = adc_data[ID_MIC_FREQ] >> ADC_DATA_SHIFT_FRQ;

    //при получении FFT_CNT_SAMPLES выборок - запуск БПФ, время сбора выборок ~3.98 мс
    if ( index >= FFT_CNT_SAMPLES ) {
        //сбор данных завершен
        index = 0;
        osEventFlagsSet( audio_event, EVN_AUDIO_START_FFT );
        AU_PIN_SET( PIN_CHK3 ); //сбор данных семплирования завершен
       }
 }

//*************************************************************************************************
// Функция возвращает значение уровня входного сигнала в зависимости от типа источника
//-------------------------------------------------------------------------------------------------
// TypeSource src - тип источника аудиосигнала
// TypeAudio type - тип канала аудиосигнала
//*************************************************************************************************
uint16_t GetAudio( TypeSource src, TypeAudio type ) {

    if ( src == SOURCE_IN ) {
        if ( type == AUDIO_LEFT )
            return (uint16_t)level_left;    //аналоговый вход аудио, левый канал
        if ( type == AUDIO_RIGHT )
            return (uint16_t)level_right;   //аналоговый вход аудио, правый канал
       }
    if ( src == SOURCE_MIC ) {
        if ( type == AUDIO_LEFT || type == AUDIO_RIGHT )
            return (uint16_t)level_mic;     //аналоговый вход аудио, микрофон
       }
    return 0;
 }

//*************************************************************************************************
// Функция возвращет указатель на данные АЦП
//-------------------------------------------------------------------------------------------------
// TypeData type  - тип данных: исходные данные ADC/данные семплирования/амплитуды частот
// uint16_t *size - указатель на размер запрашиваемых данных
// return         - указатель на данные
//*************************************************************************************************
uint16_t *GetADCData( TypeData type, uint16_t *size ) {

    if ( type == DATA_ADC ) {
        //исходные данные ADC по 5 каналам
        *size = SIZE_ARRAY( pin_adc );
        return adc_data;
       }
    if ( type == DATA_SAMPLE ) {
        //исходные данные семплирования
        *size = FFT_CNT_SAMPLES;
        return src_data;
       }
    if ( type == DATA_FREQUECY ) {
        //результрующие данные БПФ
        *size = FFT_RES_SAMPLES;
        return frq_data;
       }
    *size = 0;
    return NULL;
 }

#if BIX_FILTER_LEVEL == 1

//*************************************************************************************************
// Функция рекурсивного цифрового фильтра первого порядка (БИХ-фильтр)
// Y(n-1) - значение предыдущего выходного отсчета
// Y(n)   - значение очередного отсчета
// X(n)   - новый входной отсчет
// Y(n) = Alfa * Y(n-1) + Beta * X(n)
//-------------------------------------------------------------------------------------------------
// float prev  - значение предыдущего выходного отсчета
// float value - новый входной отсчет
//*************************************************************************************************
static void IIR1Order( float *prev, float value ) {

    float alfa = 0.9;       //90% предыдущей и 10% новой
    float beta = 1 - alfa;

    *prev = ( alfa * *prev ) + ( beta * value );
 }

#endif

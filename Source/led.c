
//*************************************************************************************************
//
// Модуль управления LED индикаторами в т.ч. матричным индикатором
//
//*************************************************************************************************

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "cmsis_os2.h"
#include "stm32f10x.h"
#include "gpio_stm32f10x.h"

#include "main.h"
#include "ports.h"
#include "parse.h"
#include "config.h"
#include "led.h"
#include "events.h"
#include "audio.h"
#include "max7219.h"
#include "font.h"

//*************************************************************************************************
// Внешние переменные
//*************************************************************************************************

//*************************************************************************************************
// Переменные с внешним доступом
//*************************************************************************************************
osEventFlagsId_t led_event = NULL;

//*************************************************************************************************
// Локальные константы
//*************************************************************************************************
#define TIME_BLINK              100         //интервал мигания индикатора (ms)
#define DIVIDE_FREQ             281250      //скрость SPI

#define OFFSET_SUB_MODE         3           //смещение влево основной цифры номера режима

//ID выходов управления индикаторами
typedef enum {
    PIN_CHK,                                //контрольный индикатор
    PIN_CS,                                 //выбор матричного дисплея
    PIN_SCK,                                //индикатор выбора линейного входа
    PIN_MOSI                                //индикатор выбора микрофона
 } LedId;
 
//Параметры конфигурирования портов вывода для управления ПЧ
static const GPIO_Config pin_led[] = {
    { PIN_CHK,  GPIOB, PIN_5,  GPIO_OUT_PUSH_PULL, GPIO_MODE_OUT50MHZ, PIN_HIGH },  //контрольный индикатор
    { PIN_CS,   GPIOB, PIN_14, GPIO_OUT_PUSH_PULL, GPIO_MODE_OUT50MHZ, PIN_HIGH },  //выбор матричного дисплея
    { PIN_SCK,  GPIOB, PIN_13, GPIO_AF_PUSHPULL,   GPIO_MODE_OUT50MHZ, PIN_LOW },   //выход тактирования данных SPI
    { PIN_MOSI, GPIOB, PIN_15, GPIO_AF_PUSHPULL,   GPIO_MODE_OUT50MHZ, PIN_LOW }    //выход MOSI данных SPI
 };

//*************************************************************************************************
// Локальные переменные
//*************************************************************************************************
static uint8_t led_data_len = 0;
static uint8_t led_data_ind = 0;
static bool init_completed = false;

//Набор команд для инициализации MAX7219
uint16_t led_init[] = { 
    REG_SCANLIMIT   | DATA_SCANLIMIT_8,     //кол-во строк в матрице
    REG_DECODEMODE  | DATA_DECODE_NONE,     //без декодирования, просто матрица
    REG_DISPLAYTEST | DATA_DISP_TEST_OFF,   //тест выкл
    REG_INTENSITY   | DATA_INTENSITY_3,     //уровень яркости
    DATA_DIGIT_0    | 0x00,                 //очистка строки 1
    DATA_DIGIT_1    | 0x00,                 //очистка строки 2
    DATA_DIGIT_2    | 0x00,                 //очистка строки 3
    DATA_DIGIT_3    | 0x00,                 //очистка строки 4
    DATA_DIGIT_4    | 0x00,                 //очистка строки 5
    DATA_DIGIT_5    | 0x00,                 //очистка строки 6
    DATA_DIGIT_6    | 0x00,                 //очистка строки 7
    DATA_DIGIT_7    | 0x00,                 //очистка строки 8
    REG_SHUTDOWN    | DATA_NORMAL_OP        //вкл отображение
 };

static uint16_t led_data[16] = { 0, };
static osSemaphoreId_t led_busy = NULL;

//*************************************************************************************************
// Атрибуты объектов RTOS
//*************************************************************************************************
static const osThreadAttr_t task1_attr = {
    .name = "Chk", 
    .stack_size = 128,
    .priority = osPriorityNormal
 };

static const osThreadAttr_t task2_attr = {
    .name = "Matrix", 
    .stack_size = 128,
    .priority = osPriorityNormal
 };

static const osSemaphoreAttr_t sem_attr = { .name = "Matrix" };
static const osEventFlagsAttr_t evn_attr = { .name = "Control" };

//*************************************************************************************************
// Прототипы локальных функций
//*************************************************************************************************
static void TaskChk( void *argument );
static void TaskLed( void *argument );
static void LedSwitch( LedId led_id );
static void InitMax7219( void );
static void StartSend( void );

//*************************************************************************************************
// Инициализация, прерывания и задачи управления
//*************************************************************************************************
void LedInit( void ) {

    SPI_InitTypeDef spi;

    //инициализация входов
    PinInit( pin_led, SIZE_ARRAY( pin_led ) );

    //вкл тактирование SPI2
    RCC_APB1PeriphClockCmd( RCC_APB1Periph_SPI2, ENABLE );
    //настройка SPI2
    spi.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_256;
    spi.SPI_CPOL              = SPI_CPOL_Low;
    spi.SPI_CPHA              = SPI_CPHA_1Edge;
    spi.SPI_DataSize          = SPI_DataSize_16b;
    //не смотря на то, что используется только передача данных, вкл режим FullDuplex
    //для корректной обработки прерывания завершения передачи данных
    spi.SPI_Direction         = SPI_Direction_2Lines_FullDuplex;
    spi.SPI_FirstBit          = SPI_FirstBit_MSB;
    spi.SPI_Mode              = SPI_Mode_Master;
    spi.SPI_NSS               = SPI_NSS_Soft;
    SPI_Init( SPI2, &spi );

    //настройка прерывания для SPI2
    NVIC_SetPriority( SPI2_IRQn, 12 );
    NVIC_EnableIRQ( SPI2_IRQn );
    //вкл SPI2
    SPI_Cmd( SPI2, ENABLE );

    //семафор блокировки, начальное состояние: семафор = 1 - доступен
    led_busy = osSemaphoreNew( 1, 1, &sem_attr );
    //очередь событий
    led_event = osEventFlagsNew( &evn_attr );
    //создаем задачу обработки команд
    osThreadNew( TaskChk, NULL, &task1_attr );
    osThreadNew( TaskLed, NULL, &task2_attr );
 }

//*************************************************************************************************
// Задача управления контрольным индикатором
//*************************************************************************************************
static void TaskChk( void *argument ) {

    for ( ;; ) {
        LedSwitch( PIN_CHK );
        osDelay( TIME_BLINK );
       }
 }

//*************************************************************************************************
// Задача управления передачи данных по SPI2 для матричного индикатора
//*************************************************************************************************
static void TaskLed( void *argument ) {

    int32_t event;

    osEventFlagsSet( led_event, EVN_LED_INIT );
    for ( ;; ) {
        event = osEventFlagsWait( led_event, EVN_LED_MASK, osFlagsWaitAny, osWaitForever );
        if ( event < 0 )
            continue;
        //инициализация драйвера MAX7219
        if ( event & EVN_LED_INIT )
            InitMax7219();
        if ( event & EVN_LED_NEXT ) {
            //передача следующей команды
            led_data_ind++;
            if ( led_data_ind < led_data_len ) {
                StartSend();
               }
            else {
                //передача всех данных завершена
                osSemaphoreRelease( led_busy );
                if ( init_completed == false ) {
                    //инициализация драйвера MAX7219 завершена
                    init_completed = true;
                    osEventFlagsSet( ctrl_event, EVN_CNTRL_READY );
                   }
               }
           }
       }
 }

//*************************************************************************************************
// Обработка прерываний SPI2
//*************************************************************************************************
void SPI2_IRQHandler( void ) {

    if ( SPI_I2S_GetFlagStatus( SPI2, SPI_I2S_FLAG_RXNE ) && SPI_I2S_GetITStatus( SPI2, SPI_I2S_IT_RXNE ) ) {
        //чтение данных завершено
        SPI_I2S_ReceiveData( SPI2 );
        SPI_I2S_ITConfig( SPI2, SPI_I2S_IT_RXNE, DISABLE );
        PinSetCS();
        osEventFlagsSet( led_event, EVN_LED_NEXT );
       }
 }

//*************************************************************************************************
// Функция запуска передачи по SPI2
//*************************************************************************************************
static void StartSend( void ) {

    //активация сигнала CS
    PinClrCS();
    //запуск передачи
    SPI_I2S_SendData( SPI2, led_data[led_data_ind] );
    //разрешим прерывание по окончанию передачи
    SPI_I2S_ITConfig( SPI2, SPI_I2S_IT_RXNE, ENABLE );
 }

//*************************************************************************************************
// Функция ииициализации драйвера MAX7219 матричного индикатора
//*************************************************************************************************
static void InitMax7219( void ) {

    if ( osSemaphoreGetCount( led_busy ) )
        osSemaphoreAcquire( led_busy, osWaitForever ); //т.к. есть доступый токен - заберем его
    //подготовка данных
    led_data_ind = 0;
    led_data_len = SIZE_ARRAY( ( led_init ) );
    memset( (uint8_t *)&led_data, 0x00, sizeof( led_data ) );
    memcpy( (uint8_t *)&led_data, (uint8_t *)&led_init, sizeof( led_init ) );
    StartSend();
 }

//*************************************************************************************************
// Функция выполняет очистку дисплея 
//*************************************************************************************************
void LedClear( void ) {

    uint16_t row;
    
    if ( init_completed == false )
        return;
    //формирование команды и данных
    for ( row = 0; row < 8; row++ )
        led_data[row] = ( ( row + 1 ) << 8 ); //очистка дисплея
    StartSend();
 }

//*************************************************************************************************
// Функция вывода данных на матричный индикатор
//-------------------------------------------------------------------------------------------------
// uint8_t *ptr - указатель на данные для вывода, если ptr = NULL - выполняется очистка индикатора
//*************************************************************************************************
void LedData( uint8_t *ptr ) {

    uint16_t row;
    
    if ( init_completed == false )
        return;
    //ждем пока токен освободится
    osSemaphoreAcquire( led_busy, osWaitForever );
    led_data_ind = 0;
    led_data_len = 8;
    memset( (uint8_t *)&led_data, 0x00, sizeof( led_data ) );
    //формирование команды и данных
    for ( row = 0; row < 8; row++ ) {
        if ( ptr != NULL )
            led_data[row] = ( ( row + 1 ) << 8 ) | *ptr++;  //запись данных
        else led_data[row] = ( ( row + 1 ) << 8 );          //очистка дисплея
       }
    StartSend();
 }

//*************************************************************************************************
// Функция вывода символа на матричный индикатор
//-------------------------------------------------------------------------------------------------
// uint8_t ch   - код символа: 0 ... 9
// uint8_t sub  - код подрежима: 0 ... 4
// ModeLed mode - режим вывода: 1/2 символа
//*************************************************************************************************
void LedChar( uint8_t ch, uint8_t sub, ModeLed mode ) {

    uint16_t row;

    if ( init_completed == false )
        return;
    //ждем пока токен освободится
    osSemaphoreAcquire( led_busy, osWaitForever );
    led_data_ind = 0;
    led_data_len = SIZE_ARRAY( ( led_data ) );
    memset( (uint8_t *)&led_data, 0x00, sizeof( led_data ) );
    //формирование команды и данных
    for ( row = 0; row < 8; row++ ) {
        led_data[row] = ( ( row + 1 ) << 8 );
        if ( row < 7 )
            led_data[row] |= font5x7[ch][row] << ( mode == MODE_DIGIT1 ? 1 : 3 );
       }
    if ( mode == MODE_DIGIT2 ) {
        //добавляем символ подрежима
        for ( row = OFFSET_SUB_MODE; row < 8; row++ )
            led_data[row] |= sub_font_freq[sub][row - OFFSET_SUB_MODE];
       }
    if ( mode == MODE_DIGIT3 ) {
        //добавляем символ подрежима
        for ( row = OFFSET_SUB_MODE; row < 8; row++ )
            led_data[row] |= sub_font_mode[sub][row - OFFSET_SUB_MODE];
       }
    StartSend();
 }

//*************************************************************************************************
// Функция вывода гистограммы на матричный индикатор
//-------------------------------------------------------------------------------------------------
// uint8_t *ptr - указатель на данные для вывода, индекс данных - номер колонки: 0 ... 7
//                значение данных - кол-во отображаемых точек: 0 ... 8
//*************************************************************************************************
void LedBarChart( uint8_t *bar ) {

    uint16_t row;
    uint8_t val, data, mask, level, *ptr;

    if ( init_completed == false )
        return;
    //ждем пока токен освободится
    osSemaphoreAcquire( led_busy, osWaitForever );
    led_data_ind = 0;
    led_data_len = SIZE_ARRAY( ( led_data ) );
    memset( (uint8_t *)&led_data, 0x00, sizeof( led_data ) );
    //формирование команды и данных
    for ( row = 8, level = 0; row; row--, level++ ) {
        ptr = bar;
        if ( ptr != NULL ) {
            for ( data = 0, mask = 0x80; data < 8; data++, mask >>= 1, ptr++ ) {
                val = *ptr;
                //проверка на предельное значение
                if ( val > 8 )
                    val = 8;
                if ( val && level < val )
                    led_data[row - 1] |= ( ( row ) << 8 ) | mask;
                else led_data[row - 1] |= ( ( row ) << 8 );
               }
           }
        //очистка дисплея
        else led_data[row - 1] |= ( ( row ) << 8 );
       }
    StartSend();
 }

//*************************************************************************************************
// Переключение заданного индикатора
//-------------------------------------------------------------------------------------------------
// LedId led_id - ID индикатора
//*************************************************************************************************
void LedSwitch( LedId led_id ) {

    if ( GPIO_PinRead( pin_led[led_id].port, pin_led[led_id].num ) )
        GPIO_PinWrite( pin_led[led_id].port, pin_led[led_id].num, PIN_LOW );
    else GPIO_PinWrite( pin_led[led_id].port, pin_led[led_id].num, PIN_HIGH );
 }

//*************************************************************************************************
// Функция активирует сигнал CS
//*************************************************************************************************
void PinSetCS( void ) {

    GPIO_PinWrite( pin_led[PIN_CS].port, pin_led[PIN_CS].num, PIN_HIGH );
 }

//*************************************************************************************************
// Функция деактивирует сигнал CS
//*************************************************************************************************
void PinClrCS( void ) {

    GPIO_PinWrite( pin_led[PIN_CS].port, pin_led[PIN_CS].num, PIN_LOW );
 }

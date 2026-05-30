
//*************************************************************************************************
//
// Модуль обработка отладочных команд полученных по UART1
//
//*************************************************************************************************

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cmsis_os2.h"
#include "stm32f10x.h"

#include "led.h"
#include "command.h"
#include "message.h"
#include "events.h"
#include "uart.h"
#include "parse.h"
#include "config.h"
#include "version.h"
#include "control.h"
#include "vt100.h"
#include "param.h"

//*************************************************************************************************
// Внешние переменные
//*************************************************************************************************
extern uint32_t reset_flg;
extern CONFIG config;

//*************************************************************************************************
// Переменные с внешним доступом
//*************************************************************************************************
#ifdef FW_DEBUG
uint8_t dbg_press = 0;
uint8_t dbg_temp[3] = { 0, };
#endif
osEventFlagsId_t cmnd_event = NULL;

//*************************************************************************************************
// Локальные константы
//*************************************************************************************************
//расшифровка статуса задач
static char * const state_name[] = {
    "Inactive",
    "Ready",
    "Running",
    "Blocked",
    "Terminated",
    "Error"
 };

//тип вывода адреса при выводе HEX дампа
typedef enum {
    HEX_16BIT_ADDR,                         //16 бит
    HEX_32BIT_ADDR                          //32 бита
 } HEX_TYPE_ADDR;

//структура хранения и выполнения команд
typedef struct {
    char    name_cmd[20];                   //имя команды
    void    (*func)( uint8_t cnt_par );     //указатель на функцию выполнения
} CMD;

//*************************************************************************************************
// Атрибуты объектов RTOS
//*************************************************************************************************
static const osThreadAttr_t task_attr = {
    .name = "Command", 
    .stack_size = 768,
    .priority = osPriorityBelowNormal
 };

static const osEventFlagsAttr_t evn_attr = { .name = "Cmnd" };

//*************************************************************************************************
// Прототипы локальных функций
//*************************************************************************************************
static void TaskCommand( void *argument );
static void ExecCommand( char *buff );
static char *TaskStateDesc( osThreadState_t state );
static void DataHexDump( uint8_t *data, HEX_TYPE_ADDR type_addr, uint32_t addr, char *buff );

static void CmndHelp( uint8_t cnt_par );
static void CmndReset( uint8_t cnt_par );
static void CmndTask( uint8_t cnt_par );
static void CmndVersion( uint8_t cnt_par );
static void CmndFlash( uint8_t cnt_par );
static void CmndConfig( uint8_t cnt_par );

#ifdef FW_DEBUG
static void CmndVolume( uint8_t cnt_par );
static void CmndLevel( uint8_t cnt_par );
static void CmndFFT( uint8_t cnt_par );
static void CmndChart( uint8_t cnt_par );
static void TestStop( void );
#endif

#ifdef FW_RELEASE
static void CmndWdt( uint8_t cnt_par );
#endif

//*************************************************************************************************
// Локальные переменные
//*************************************************************************************************
static char buffer[160];

static const char *help = {
    "task           - Displaying a list of tasks\r\n"
    "res            - Software restart of the controller\r\n"
    "ver            - Displaying the firmware version\r\n"
    "flash [clr]    - Dump parameters at address 0x0803F800 [parameter clear]\r\n"
    "cfg [save/def] - Displaying parameter values\r\n"
    #ifdef FW_DEBUG
    "vol            - Cyclic output of signal levels\r\n"
    "lvl            - Cyclic output of signal levels\r\n"
    "fft            - Cyclic output of ADC and FFT levels\r\n"
    "bar            - Cyclic frequency response output\r\n"
    #endif
    #ifdef FW_RELEASE
    "wdt            - Forced stop WDT timer\r\n"
    #endif
    "?              - Help.\r\n"
  };

//Перечень доступных команд
static const CMD cmd[] = {
    { "task",           CmndTask },
    { "res",            CmndReset },
    { "ver",            CmndVersion },
    { "flash",          CmndFlash },
    { "cfg",            CmndConfig },
    #ifdef FW_DEBUG
    { "vol",            CmndVolume },
    { "lvl",            CmndLevel },
    { "fft",            CmndFFT },
    { "bar",            CmndChart },
    #endif
    #ifdef FW_RELEASE
    { "wdt",            CmndWdt },
    #endif
    { "?",              CmndHelp }
 };

//*************************************************************************************************
// Инициализация задачи
//*************************************************************************************************
void CommandInit( void ) {

    //очередь событий
    cmnd_event = osEventFlagsNew( &evn_attr );
    //создаем задачу обработки команд
    osThreadNew( TaskCommand, NULL, &task_attr );
}

//*************************************************************************************************
// Задача обработки очереди сообщений на выполнение команд полученных по UART1
//*************************************************************************************************
static void TaskCommand( void *argument ) {

    int32_t event;

    osEventFlagsSet( cmnd_event, EVN_CMND_STATUS );
    for ( ;; ) {
        event = osEventFlagsWait( cmnd_event, EVN_CMND_MASK, osFlagsWaitAny, osWaitForever );
        if ( event > 0 && event & EVN_CMND_STATUS ) {
            //вывод версии прошивки
            VT100Init();
            VT100ClearScreen();
            VT100SetCursorPos( 1, 1 );
            UartSendStr( Message( CONS_MSG_CRLF ) );
            sprintf( buffer, Message( CONS_MSG_READ_PARAM ), FlashDescErr( FlashStatus() ) );
            UartSendStr( buffer );
            //версия прошивки
            CmndVersion( 0 );
            UartSendStr( Message( CONS_MSG_PROMPT ) );
           }
        if ( event > 0 && event & EVN_CMND_EXEC ) {
            //выполнение команды полученной по UART1 (отладочный порт)
            ExecCommand( UartBuffer() );
            //разрешаем прием по UART1 следующей команды
            osEventFlagsSet( uart_event, EVN_UART_START );
           }
        if ( event > 0 && event & EVN_CMND_PROMPT )
            UartSendStr( Message( CONS_MSG_PROMPT ) );
       }
 }

//*************************************************************************************************
// Обработка команд полученных по UART1
//-------------------------------------------------------------------------------------------------
// char *buff - указатель на буфер с командой
//*************************************************************************************************
static void ExecCommand( char *buff ) {

    uint8_t i, cnt_par;

    //разбор параметров команды
    cnt_par = ParseCommand( buff );
    //проверка и выполнение команды
    for ( i = 0; i < SIZE_ARRAY( cmd ); i++ ) {
        if ( strcasecmp( (const char *)&cmd[i].name_cmd, GetParamVal( IND_PAR_CMND ) ) )
            continue;
        UartSendStr( Message( CONS_MSG_CRLF ) );
        //выполнение команды
        cmd[i].func( cnt_par );
        UartSendStr( Message( CONS_MSG_PROMPT ) );
        return;
       }
    if ( i == SIZE_ARRAY( cmd ) && strlen( GetParamVal( IND_PAR_CMND ) ) ) {
        //команда не найдена в списке доступных
        UartSendStr( Message( CONS_MSG_UNKN_CMND ) );
        UartSendStr( Message( CONS_MSG_PROMPT ) );
        return;
       }
    if ( i == SIZE_ARRAY( cmd ) && !strlen( GetParamVal( IND_PAR_CMND ) ) ) {
        //пустой ввод
        #ifdef FW_DEBUG
        TestStop();
        #endif
        UartSendStr( Message( CONS_MSG_PROMPT ) );
        return;
       }
 }

//*************************************************************************************************
// Останов таймера WDT
//-------------------------------------------------------------------------------------------------
// uint8_t cnt_par - кол-во параметров
//*************************************************************************************************
#if defined( FW_RELEASE )
static void CmndWdt( uint8_t cnt_par ) {

    osThreadSuspend( task_control );
 }
#endif

//*************************************************************************************************
// Перезапуск контроллера
//-------------------------------------------------------------------------------------------------
// uint8_t cnt_par - кол-во параметров
//*************************************************************************************************
static void CmndReset( uint8_t cnt_par ) {

    NVIC_SystemReset();
}

//*************************************************************************************************
// Вывод подсказки по доступным командам
//-------------------------------------------------------------------------------------------------
// uint8_t cnt_par - кол-во параметров
//*************************************************************************************************
static void CmndHelp( uint8_t cnt_par ) {

    UartSendStr( (char *)help );
 }

//*********************************************************************************************
// Вывод статистики по задачам
//-------------------------------------------------------------------------------------------------
// uint8_t cnt_par - кол-во параметров включая команду
//*********************************************************************************************
static void CmndTask( uint8_t cnt_par ) {

    uint8_t i;
    const char *name;
    osThreadState_t state;
    osPriority_t priority;
    osThreadId_t th_id[20];
    uint32_t cnt_task, stack_space, stack_size; 

    //вывод шапки параметров
    UartSendStr( Message( CONS_MSG_TASK_HDR ) );
    UartSendStr( Message( CONS_MSG_DELIM ) );
    //заполним весь массив th_id значением NULL
    memset( th_id, 0x00, sizeof( th_id ) );
    cnt_task = osThreadGetCount();
    cnt_task = osThreadEnumerate( &th_id[0], sizeof( th_id )/sizeof( th_id[0] ) );
    for ( i = 0; i < cnt_task; i++ ) {
        state = osThreadGetState( th_id[i] );
        priority = osThreadGetPriority( th_id[i] );
        stack_size = osThreadGetStackSize( th_id[i] );
        stack_space = osThreadGetStackSpace( th_id[i] );
        name = osThreadGetName( th_id[i] );
        if ( name != NULL && strlen( name ) )
            sprintf( buffer, "%2u %-16s    %2u    %-10s %5u %5u\r\n", i + 1, name, priority, TaskStateDesc( state ), stack_size, stack_space );
        else sprintf( buffer, "%2u ID = %-11u    %2u    %-10s %5u %5u\r\n", i + 1, (uint32_t)th_id[i], priority, TaskStateDesc( state ), stack_size, stack_space );
        UartSendStr( buffer );
       }
    UartSendStr( Message( CONS_MSG_DELIM ) );
 }

//*************************************************************************************************
// Вывод номера и даты версий
//-------------------------------------------------------------------------------------------------
// uint8_t cnt_par - кол-во параметров
//*************************************************************************************************
static void CmndVersion( uint8_t cnt_par ) {

    //#ifdef FW_DEBUG
    //RCC_ClocksTypeDef RCC_Clocks;
    //#endif

    //источник перезапуска контроллера
    sprintf( buffer, "Source reset: ......... %s\r\n", ResetSrcDesc( reset_flg ) );
    UartSendStr( buffer );
    sprintf( buffer, "FirmWare version: ..... %s\r\n", FWVersion( GetFwVersion() ) );
    UartSendStr( buffer );
    sprintf( buffer, "FirmWare date build: .. %s\r\n", FWDate( GetFwDate() ) );
    UartSendStr( buffer );
    sprintf( buffer, "FirmWare time build: .. %s\r\n", FWTime( GetFwTime() ) );
    UartSendStr( buffer );
    //#ifdef FW_DEBUG
    //RCC_GetClocksFreq( &RCC_Clocks );
    //sprintf( buffer, "\r\nSYSCLK = %u\r\nHCLK   = %u\r\nPCLK1  = %u\r\nPCLK2  = %u\r\nADCCLK = %u\r\n", 
    //         RCC_Clocks.SYSCLK_Frequency, RCC_Clocks.HCLK_Frequency, RCC_Clocks.PCLK1_Frequency, RCC_Clocks.PCLK2_Frequency, RCC_Clocks.ADCCLK_Frequency );
    //UartSendStr( buffer );
    //#endif
 }

//*************************************************************************************************
// Вывод дампа данных FLASH памяти в HEX формате 
//-------------------------------------------------------------------------------------------------
// uint8_t cnt_par - кол-во параметров
//*************************************************************************************************
static void CmndFlash( uint8_t cnt_par ) {

    uint8_t dw, dwi, dw_cnt, data_hex[16];
    uint32_t *source_addr, *dest_addr;

    if ( cnt_par == 1 ) {
        source_addr = (uint32_t *)FLASH_DATA_ADDRESS;
        dw_cnt = sizeof( FLASH_DATA ) / sizeof( uint32_t );
        for ( dw = 0; dw < dw_cnt; dw += 4 ) {
            dest_addr = (uint32_t *)&data_hex;
            //читаем значение только как WORD (по 4 байта)
            for ( dwi = 0; dwi < 4; dwi++, dest_addr++, source_addr++ )
                *dest_addr = *(__IO uint32_t *)source_addr;
            //вывод дампа
            DataHexDump( data_hex, HEX_32BIT_ADDR, (uint32_t)source_addr - 16, buffer );
            UartSendStr( buffer );
            if ( !( (uint32_t)source_addr & 0x000000FF ) )
                UartSendStr( Message( CONS_MSG_CRLF ) );
           }
        return;
       }
    if ( cnt_par == 2 && !strcasecmp( GetParamVal( IND_PARAM1 ), "clr" ) ) {
        sprintf( buffer, Message( CONS_MSG_SAVE_PARAM ), FlashDescErr( ConfigSave( SAVE_CLEAR ) ) );
        UartSendStr( buffer );
        UartSendStr( Message( CONS_MSG_CRLF ) );
        return;
       }
    UartSendStr( Message( CONS_MSG_ERR_PARAM ) );
 }

//*************************************************************************************************
// Вывод значений параметров, сброс значений параметров по умолчанию, сохранение параметров
//-------------------------------------------------------------------------------------------------
// uint8_t cnt_par - кол-во параметров
//*************************************************************************************************
static void CmndConfig( uint8_t cnt_par ) {

    if ( cnt_par == 1 ) {
        ParamView( PAR_ALL );
        return;
       }
    if ( cnt_par == 2 && !strcasecmp( GetParamVal( IND_PARAM1 ), "save" ) ) {
        sprintf( buffer, Message( CONS_MSG_SAVE_PARAM ), FlashDescErr( ConfigSave( SAVE_DATA ) ) );
        UartSendStr( buffer );
        UartSendStr( Message( CONS_MSG_CRLF ) );
        return;
       }
    if ( cnt_par == 2 && !strcasecmp( GetParamVal( IND_PARAM1 ), "def" ) ) {
        sprintf( buffer, Message( CONS_MSG_SAVE_PARAM ), FlashDescErr( ConfigSaveDef() ) );
        UartSendStr( buffer );
        UartSendStr( Message( CONS_MSG_CRLF ) );
        return;
       }
    UartSendStr( Message( CONS_MSG_ERR_PARAM ) );
 }

#ifdef FW_DEBUG

//*************************************************************************************************
// Запуск динамического вывода уровня входных сигналов в виде горизонтальной гистограммы
//-------------------------------------------------------------------------------------------------
// uint8_t cnt_par - кол-во параметров
//*************************************************************************************************
static void CmndVolume( uint8_t cnt_par ) {

    osEventFlagsSet( level_event, EVN_TEST_START | TEST_VOL );
 }

//*************************************************************************************************
// Запуск динамического вывода максимумов уровней входных сигналов
//-------------------------------------------------------------------------------------------------
// uint8_t cnt_par - кол-во параметров
//*************************************************************************************************
static void CmndLevel( uint8_t cnt_par ) {

    osEventFlagsSet( level_event, EVN_TEST_START | TEST_MAX );
 }

//*************************************************************************************************
// Запуск динамического вывода уровня входных сигналов БПФ
//-------------------------------------------------------------------------------------------------
// uint8_t cnt_par - кол-во параметров
//*************************************************************************************************
static void CmndFFT( uint8_t cnt_par ) {

    osEventFlagsSet( level_event, EVN_TEST_START | TEST_FFT );
 }

//*************************************************************************************************
// Запуск динамического вывода уровня входных сигналов БПФ в виде горизонтальной гистограммы
//-------------------------------------------------------------------------------------------------
// uint8_t cnt_par - кол-во параметров
//*************************************************************************************************
static void CmndChart( uint8_t cnt_par ) {

    osEventFlagsSet( level_event, EVN_TEST_START | TEST_CHART );
 }

//*************************************************************************************************
// Выкл динамического вывода уровней входных сигналов, результата БПФ и гистограммы
//*************************************************************************************************
static void TestStop( void ) {

    osEventFlagsSet( level_event, EVN_TEST_STOP );
 }

#endif

//*************************************************************************************************
// Вывод одной строки дампа данных в HEX формате 
//-------------------------------------------------------------------------------------------------
// 0x0000: 00 00 00 00 00 00 00 00  00 00 00 00 00 00 00 00  ................
// uint8_t *data           - указатель на массив данных 
// HEX_TYPE_ADDR type_addr - разрядность выводимого адреса 16/32 бита
// uint16_t addr           - адрес для вывода 
// char *buff              - указатель на буфер для размещения результата
//*************************************************************************************************
static void DataHexDump( uint8_t *data, HEX_TYPE_ADDR type_addr, uint32_t addr, char *buff ) {

    char *ptr, ch;
    uint8_t offset;

    ptr = buff;
    //вывод адреса строки
    if ( type_addr == HEX_16BIT_ADDR )
        ptr += sprintf( ptr, "0x%04X: ", addr );
    else ptr += sprintf( ptr, "0x%08X: ", addr );
    //вывод HEX данных
    for ( offset = 0; offset < 16; offset++ ) {
        ch = *( data + offset );
        //выводим HEX коды
        if ( ( offset & 0x07 ) == 7 )
            ptr += sprintf( ptr, "%02X  ", ch );
        else ptr += sprintf( ptr, "%02X ", ch );
       }
    //выводим символы
    for ( offset = 0; offset < 16; offset++ ) {
        ch = *( data + offset );
        if ( ch >= 32 && ch < 127 )
            ptr += sprintf( ptr, "%c", ch );
        else ptr += sprintf( ptr, "." );
       }
    ptr += sprintf( ptr, "\r\n" );
 }

//*************************************************************************************************
// Возвращает расшифровку статуса задачи
//-------------------------------------------------------------------------------------------------
// osThreadState_t state - код статуса
//*************************************************************************************************
static char *TaskStateDesc( osThreadState_t state ) {

    if ( state == osThreadInactive )
        return state_name[0];
    if ( state == osThreadReady )
        return state_name[1];
    if ( state == osThreadRunning )
        return state_name[2];
    if ( state == osThreadBlocked )
        return state_name[3];
    if ( state == osThreadTerminated )
        return state_name[4];
    if ( state == osThreadError )
        return state_name[5];
    return NULL;
 }

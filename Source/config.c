
//*************************************************************************************************
//
// Модуль чтения/записи параметров в/из FLASH память
//
//*************************************************************************************************

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "config.h"
#include "parse.h"
#include "crc16.h"
#include "uart.h"
#include "events.h"
#include "message.h"
#include "param.h"

#include "stm32f10x.h"
#include "cmsis_os2.h"

//*************************************************************************************************
// Переменные с внешним доступом
//*************************************************************************************************
CONFIG config;
FLASH_DATA flash_data;
uint16_t flash_status;

//*************************************************************************************************
// Локальные константы
//*************************************************************************************************

//*************************************************************************************************
// Локальные переменные
//*************************************************************************************************
static char result[20];
/////static char buffer[60];
//расшифровка кодов записи во FLASH память
static char * const mask_error[]  = { "UNLOCK-", "ERASE-", "PROGRAM-", "LOCK-", "DEFAULT" };
static char * const flash_error[] = { "OK", "BUSY", "PROG", "WRP", "COMPLETE", "TIMEOUT" };

//*************************************************************************************************
// Прототипы локальных функций
//*************************************************************************************************

//*************************************************************************************************
// Инициализация параметров настроек значениями из FLASH
//-------------------------------------------------------------------------------------------------
// return = FLASH_Status - результат чтения/записи параметров
//*************************************************************************************************
uint16_t ConfigInit( void ) {

    bool change = false;
    uint16_t dw, dw_cnt;
    uint16_t def_value = 0;
    uint32_t *source_addr, *dest_addr;
    uint32_t *ptr_cofig, ptr_flash;

    source_addr = (uint32_t *)FLASH_DATA_ADDRESS;
    dest_addr = (uint32_t *)&flash_data;
    dw_cnt = sizeof( flash_data ) / sizeof( uint32_t );
    //читаем значение только как WORD по 4 байта
    for ( dw = 0; dw < dw_cnt; dw++ ) {
        *dest_addr = *(__IO uint32_t *)source_addr;
        source_addr++, 
        dest_addr++;
       }
    //проверка контрольной суммы
    if ( CalcCRC16( (uint8_t *)&flash_data, sizeof( flash_data ) ) ) {
        //контрольная сумма не совпала
        change = true;
        def_value = ERR_DEFAULT;
        ParamDefault();
       }
    else {
        memcpy( (uint8_t *)&config, (uint8_t *)&flash_data.data, sizeof( config ) );
        ParamCheck();
       }
    if ( change == false )
        return FLASH_COMPLETE;
    //было изменение параметра, сохраним новое значения
    //разблокируем память
    FLASH_Unlock();
    flash_status = FLASH_GetStatus();
    if ( flash_status != FLASH_COMPLETE )
        return flash_status = ( def_value | flash_status | (uint16_t)ERR_FLASH_UNLOCK );
    //стирание страницы памяти
    flash_status = FLASH_ErasePage( FLASH_DATA_ADDRESS );
    if ( flash_status != FLASH_COMPLETE )
        return flash_status = ( def_value | flash_status | (uint16_t)ERR_FLASH_ERASE );
    //запись в FLASH память по 4 байта (32 бита)
    ptr_cofig = (uint32_t *)&flash_data;
    ptr_flash = FLASH_DATA_ADDRESS;
    for ( dw = 0; dw < dw_cnt; dw++, ptr_cofig++, ptr_flash += sizeof( uint32_t ) ) {
        flash_status = FLASH_ProgramWord( ptr_flash, *ptr_cofig );
        if ( flash_status != FLASH_COMPLETE )
            return flash_status = ( def_value | flash_status | (uint16_t)ERR_FLASH_PROGRAMM );
       }
    //блокировка памяти
    FLASH_Lock();
    flash_status = FLASH_GetStatus();
    if ( flash_status != FLASH_COMPLETE )
        return flash_status = ( def_value | flash_status | (uint16_t)ERR_FLASH_LOCK );
    else return flash_status = ( def_value | flash_status );
 }

//*************************************************************************************************
// Функция сохраняет значения параметров в FLASH памяти
//-------------------------------------------------------------------------------------------------
// TypeSave type         - тип записи: сохранение/сброс значений параметров
// return = FLASH_Status - результат чтения/записи параметров
//*************************************************************************************************
uint16_t ConfigSave( TypeSave type ) {

    uint16_t dw, dw_cnt;
    uint32_t *ptr_cofig, ptr_flash;

    osThreadSuspend( task_control );
    //начало критической секция кода
    osKernelLock();
    //разблокируем память
    FLASH_Unlock();
    FLASH_SetLatency( FLASH_Latency_2 );
    flash_status = FLASH_GetStatus();
    if ( flash_status != FLASH_COMPLETE ) {
        //окончание критической секция кода
        osKernelUnlock();
        osThreadSuspend( task_control );
        return flash_status = ( flash_status | (uint16_t)ERR_FLASH_UNLOCK );
       }
    //стирание страницы памяти
    flash_status = FLASH_ErasePage( FLASH_DATA_ADDRESS );
    if ( flash_status != FLASH_COMPLETE ) {
        //окончание критической секция кода
        osKernelUnlock();
        osThreadResume( task_control );
        return flash_status = ( flash_status | (uint16_t)ERR_FLASH_ERASE );
       }
    if ( type == SAVE_DATA ) {
        //подготовка блока с параметрами для записи
        memset( (uint8_t *)&flash_data, 0x00, sizeof( flash_data ) );
        memcpy( (uint8_t *)&flash_data.data, (uint8_t *)&config, sizeof( config ) );
        flash_data.crc = CalcCRC16( (uint8_t *)&flash_data.data, sizeof( flash_data.data ) );
       }
    if ( type == SAVE_CLEAR )
        memset( (uint8_t *)&flash_data, 0xFF, sizeof( flash_data ) );
    //запись в FLASH память только как WORD по 4 байта
    ptr_cofig = (uint32_t *)&flash_data;
    ptr_flash = FLASH_DATA_ADDRESS;
    dw_cnt = sizeof( flash_data ) / sizeof( uint32_t );
    for ( dw = 0; dw < dw_cnt; dw++, ptr_cofig++, ptr_flash += sizeof( uint32_t ) ) {
        flash_status = FLASH_ProgramWord( ptr_flash, *ptr_cofig );
        if ( flash_status != FLASH_COMPLETE ) {
            //окончание критической секция кода
            osKernelUnlock();
            osThreadResume( task_control );
            return flash_status = ( flash_status | (uint16_t)ERR_FLASH_PROGRAMM );
           }
       }
    //блокировка памяти
    FLASH_Lock();
    //окончание критической секция кода
    osKernelUnlock();
    osThreadResume( task_control );
    flash_status = FLASH_GetStatus();
    if ( flash_status != FLASH_COMPLETE )
        return flash_status = ( flash_status | (uint16_t)ERR_FLASH_LOCK );
    else return flash_status;
 }

//*************************************************************************************************
// Установка значений параметров по умолчанию
//*************************************************************************************************
uint16_t ConfigSaveDef( void ) {

    ParamDefault();
    return ConfigSave( SAVE_DATA );
 }
 
//*************************************************************************************************
// Функция возвращает статус чтения/записи FLASH памяти
//*************************************************************************************************
uint16_t FlashStatus( void ) {

    return flash_status;
 }

//*************************************************************************************************
// Функция возвращает текстовую расшифровку ошибок при записи во FLASH
//-------------------------------------------------------------------------------------------------
// uint8_t error - результат чтения/записи параметров
// return        - адрес строки с расшифровкой кода ошибки
//*************************************************************************************************
char *FlashDescErr( uint16_t error ) {

    if ( !error )
        return flash_error[error];
    memset( result, 0x00, sizeof( result ) );
    if ( ( error & ERR_DEFAULT ) == ERR_DEFAULT ) {
        strcpy( result, mask_error[4] );
        return result;
       }
    //источник ошибки
    if ( error & ERR_FLASH_UNLOCK )
        strcpy( result, mask_error[0] );
    if ( error & ERR_FLASH_ERASE )
        strcpy( result, mask_error[1] );
    if ( error & ERR_FLASH_PROGRAMM )
        strcpy( result, mask_error[2] );
    if ( error & ERR_FLASH_LOCK )
        strcpy( result, mask_error[3] );
    //ошибка функции
    strcat( result, flash_error[error & 0x0F] );
    return result;
 }

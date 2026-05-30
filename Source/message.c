                                 
//*************************************************************************************************
//
// Модуль текстовых сообщений
//
//*************************************************************************************************

#include <string.h>
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>

#include "cmsis_os2.h"

#include "uart.h"
#include "message.h"
#include "parse.h"

//*************************************************************************************************
// Локальные переменные
//*************************************************************************************************
static char temp[100];

static char * const reset_desc[] = { "PINRST ", "PORRST ", "SFTRST ", "IWDGRST ", "WWDGRST ", "LPWRRST " };

//*************************************************************************************************
// Сообщения консоли
//*************************************************************************************************
static char * const cons_msg[] = { 
    "\r\n",                                                         //CONS_MSG_CRLF
    "\r\n>",                                                        //CONS_MSG_PROMPT
    "OK\r\n",                                                       //CONS_MSG_OK
    "ERROR\r\n",                                                    //CONS_MSG_ERROR
    "\r\nUnknown command\r\n",                                      //CONS_MSG_UNKN_CMND
    "Invalid parameter\r\n",                                        //CONS_MSG_ERR_PARAM
    "Reading parameters: ... %s\r\n",                               //CONS_MSG_READ_PARAM
    "Saving parameters: %s\r\n",                                    //CONS_MSG_SAVE_PARAM
    "Setting default\r\n",                                          //CONS_MSG_PARAM_DEF
    "----------------------------------------------------\r\n",     //CONS_MSG_DELIM
    "\r\n   Name thread     Priority  State      Stack Unused\r\n", //CONS_MSG_TASK_HDR
    "FirmWare version: ..... ",                                     //CONS_MSG_APP_VER
    "FirmWare date build: .. ",                                     //CONS_MSG_APP_DATE
    "FirmWare time build: .. ",                                     //CONS_MSG_APP_TIME
    "SOURCE: LINE-IN\r\n",                                          //CONS_MSG_LINE_IN,
    "SOURCE: MICROPHONE\r\n",                                       //CONS_MSG_LINE_MIC
    "NOISE MEASURE ...\r\n"                                         //CONS_MSG_NOISE_MEASURE
 };

//*************************************************************************************************
// Возвращает указатель на строку текстового сообщения
// ConsMesage id_mess - ID сообщения
// return             - указатель на строку
//*************************************************************************************************
char *Message( ConsMessage id_mess ) {

    if ( id_mess < SIZE_ARRAY( cons_msg ) )
        return cons_msg[id_mess];
    else return NULL;
 }

//*************************************************************************************************
// Функция озвращает расшифровку источника сброса микроконтроллера
//-------------------------------------------------------------------------------------------------
// return - указатель на строку с расшифровкой источника сброса
//*************************************************************************************************
char *ResetSrcDesc( uint32_t res_flg ) {

    uint8_t i, mask = 0x01;

    memset( temp, 0x00, sizeof( temp ) );
    for ( i = 0; i < SIZE_ARRAY( reset_desc ); i++, mask <<= 1 ) {
        if ( res_flg & mask )
            strcat( temp, reset_desc[i] );
       }
    return temp;
 }

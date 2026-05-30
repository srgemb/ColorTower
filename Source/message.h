
#ifndef __MESSAGE_H
#define __MESSAGE_H

#include <stdint.h>
#include <stdbool.h>

//*************************************************************************************************
// ID сообщений консоли
//*************************************************************************************************
typedef enum {
    CONS_MSG_CRLF,                          //\r\n
    CONS_MSG_PROMPT,                        //\r\n>
    CONS_MSG_OK,                            //OK\r\n
    CONS_MSG_ERROR,                         //ERROR\r\n
    CONS_MSG_UNKN_CMND,                     //Unknown command\r\n
    CONS_MSG_ERR_PARAM,                     //Invalid parameter\r\n
    CONS_MSG_READ_PARAM,                    //Reading parameters: ... %s\r\n
    CONS_MSG_SAVE_PARAM,                    //Saving parameters: ... %s\r\n
    CONS_MSG_PARAM_DEF,                     //Setting default\r\n
    CONS_MSG_DELIM,                         //----------------------------------------------------\r\n
    CONS_MSG_TASK_HDR,                      //   Name thread     Priority  State      Stack Unused\r\n
    CONS_MSG_APP_VER,                       //FirmWare version: .....
    CONS_MSG_APP_DATE,                      //FirmWare date build: ..
    CONS_MSG_APP_TIME,                      //FirmWare time build: ..
    CONS_MSG_LINE_IN,                       //SOURCE: LINE-IN
    CONS_MSG_LINE_MIC,                      //SOURCE: MICROPHONE
    CONS_MSG_NOISE_MEASURE                  //NOISE MEASURE ...
 } ConsMessage;

//*************************************************************************************************
// Функции управления
//*************************************************************************************************
char *Message( ConsMessage id_mess );
char *ResetSrcDesc( uint32_t res_flg );

#endif 


#ifndef __MAX7219_H
#define __MAX7219_H

//Старшие биты команд управления
#define REG_NOOP                0x0000      //
#define REG_DECODEMODE          0x0900      //команда доекдирования
#define REG_INTENSITY           0x0A00      //команда упраления яркостью свечения
#define REG_SCANLIMIT           0x0B00      //команда кол-ва линий сканирования
#define REG_SHUTDOWN            0x0C00      //команда вкл/выкл
#define REG_DISPLAYTEST         0x0F00      //команда тестирования индикации

#define DATA_NOOP               0x0000      //

#define DATA_DECODE_NONE        0x0000      //декодирование не используется

#define DATA_INTENSITY_1        0x0000      //яркость 1
#define DATA_INTENSITY_2        0x0001      //яркость 2
#define DATA_INTENSITY_3        0x0002      //яркость 3
#define DATA_INTENSITY_4        0x0003      //яркость 4
#define DATA_INTENSITY_5        0x0004      //яркость 5
#define DATA_INTENSITY_6        0x0005      //яркость 6
#define DATA_INTENSITY_7        0x0006      //яркость 7
#define DATA_INTENSITY_8        0x0007      //яркость 8
#define DATA_INTENSITY_9        0x0008      //яркость 9
#define DATA_INTENSITY_10       0x0009      //яркость 10
#define DATA_INTENSITY_11       0x000A      //яркость 11
#define DATA_INTENSITY_12       0x000B      //яркость 12
#define DATA_INTENSITY_13       0x000C      //яркость 13
#define DATA_INTENSITY_14       0x000D      //яркость 14
#define DATA_INTENSITY_15       0x000E      //яркость 15
#define DATA_INTENSITY_16       0x000F      //яркость 16

#define DATA_SCANLIMIT_1        0x0000      //линий сканирования 1
#define DATA_SCANLIMIT_2        0x0001      //линий сканирования 2
#define DATA_SCANLIMIT_3        0x0002      //линий сканирования 3
#define DATA_SCANLIMIT_4        0x0003      //линий сканирования 4
#define DATA_SCANLIMIT_5        0x0004      //линий сканирования 5
#define DATA_SCANLIMIT_6        0x0005      //линий сканирования 6
#define DATA_SCANLIMIT_7        0x0006      //линий сканирования 7
#define DATA_SCANLIMIT_8        0x0007      //линий сканирования 8

#define DATA_SHUTDOWN           0x0000      //выкл дисплей
#define DATA_NORMAL_OP          0x0001      //вкл дисплей

#define DATA_DISP_TEST_OFF      0x0000      //выкл тест
#define DATA_DISP_TEST_ON       0x0001      //вкл тест

#define DATA_DIGIT_0            0x0100      //данные строка 1
#define DATA_DIGIT_1            0x0200      //данные строка 2
#define DATA_DIGIT_2            0x0300      //данные строка 3
#define DATA_DIGIT_3            0x0400      //данные строка 4
#define DATA_DIGIT_4            0x0500      //данные строка 5
#define DATA_DIGIT_5            0x0600      //данные строка 6
#define DATA_DIGIT_6            0x0700      //данные строка 7
#define DATA_DIGIT_7            0x0800      //данные строка 8

#endif

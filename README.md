# iec-101
серверная и клиент части мэк 101
Серверная часть собрана под AT32F437. Но сама часть 101 отдельно. 
Клиенская часть собрана под Ubutu. Подключил для отладки VSPE Split. Порты 5 и 6 через физ. порт у меня 3.
все настройки по умолчанию в iec101.h 
#ifndef IEC101_H
#define IEC101_H

#include "at32f435_437.h"

/* Конфигурация (под FreyrSCADA) */
#define IEC101_LINK_ADDR        1
#define IEC101_LINK_ADDR_SIZE   1      /* ← добавьте эту строку */
#define IEC101_COT_SIZE         1
#define IEC101_CA               1
#define IEC101_CA_SIZE          1
#define IEC101_IOA_SIZE         1
#define IEC101_DI_COUNT         16
#define IEC101_AI_COUNT         8
#define IEC101_QUEUE_SIZE       64

void iec101_init(void);
void iec101_parse_frame(uint8_t *buf, uint16_t len);
void iec101_tick_1s(void);
void iec101_tick_1ms(void);          /* Вызывать из прерывания системного таймера 1 кГц */
uint64_t iec101_get_time_ms(void);   /* Потокобезопасное чтение времени в миллисекундах */
uint8_t iec101_is_time_synced(void); /* Проверка, была ли хоть одна синхронизация с мастером */
void iec101_send_dma(uint8_t *buf, uint16_t len);

#endif

16 DI и 8 AI 
 

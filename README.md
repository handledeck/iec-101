# iec-101

Серверная и клиентская части протокола МЭК 60870-5-101.

## Состав

- **Серверная часть** — собрана под AT32F437. Сама реализация протокола 101
  выделена отдельно от платформенного кода.
- **Клиентская часть** — собрана под Ubuntu.

## Отладка

Для отладки используется **VSPE Split**: порты **5** и **6** проброшены
через физический порт **3**.

## Конфигурация

Все настройки по умолчанию заданы в `iec101.h`:

```c
#ifndef IEC101_H
#define IEC101_H

#include "at32f435_437.h"

/* Конфигурация (под FreyrSCADA) */
#define IEC101_LINK_ADDR        1
#define IEC101_LINK_ADDR_SIZE   1   /* Размер адреса звена */
#define IEC101_COT_SIZE         1   /* Размер cause of transmission */
#define IEC101_CA               1   /* Common address */
#define IEC101_CA_SIZE          1   /* Размер common address */
#define IEC101_IOA_SIZE         1   /* Размер information object address */
#define IEC101_DI_COUNT         16  /* Дискретные входы */
#define IEC101_AI_COUNT         8   /* Аналоговые входы */
#define IEC101_QUEUE_SIZE       64  /* Размер очереди событий */

void iec101_init(void);
void iec101_parse_frame(uint8_t *buf, uint16_t len);
void iec101_tick_1s(void);
void iec101_tick_1ms(void);          /* Вызывать из прерывания системного таймера 1 кГц */
uint64_t iec101_get_time_ms(void);   /* Потокобезопасное чтение времени в миллисекундах */
uint8_t iec101_is_time_synced(void); /* Проверка, была ли хоть одна синхронизация с мастером */
void iec101_send_dma(uint8_t *buf, uint16_t len);

#endif /* IEC101_H */
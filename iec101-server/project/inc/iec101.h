#ifndef IEC101_H
#define IEC101_H

#include <stdint.h>

/* Конфигурация (под FreyrSCADA) */
#define IEC101_LINK_ADDR        1
#define IEC101_LINK_ADDR_SIZE   1
#define IEC101_COT_SIZE         1
#define IEC101_CA               1
#define IEC101_CA_SIZE          1
#define IEC101_IOA_SIZE         1
#define IEC101_DI_COUNT         16
#define IEC101_AI_COUNT         8
#define IEC101_QUEUE_SIZE       64

/* Callback отправки кадра */
typedef void (*iec101_send_fn)(const uint8_t *buf, uint16_t len);

/* Callback синхронизации времени: мастер прислал C_CS_NA_1.
 * Приложение решает, что делать с новым временем (epoch ms, UTC). */
typedef void (*iec101_time_sync_fn)(uint64_t new_time_ms);

/* Инициализация.
 *   send_fn       — функция отправки кадра (обязательна).
 *   time_sync_fn  — вызывается при синхронизации времени мастером (может быть NULL). */
void iec101_init(iec101_send_fn send_fn, iec101_time_sync_fn time_sync_fn);

/* Разбор входящего кадра от мастера */
void iec101_parse_frame(uint8_t *buf, uint16_t len);

/* Публикация изменений данных из приложения.
 *   timestamp_ms — время события в epoch ms (UTC), передаёт приложение. */
void iec101_push_di(uint16_t ioa, uint8_t value, uint64_t timestamp_ms);
void iec101_push_ai(uint16_t ioa, float value, uint64_t timestamp_ms);

#endif
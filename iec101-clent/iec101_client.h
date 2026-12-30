#ifndef IEC101_CLIENT_H
#define IEC101_CLIENT_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

  /* ==================== НАСТРОЙКИ ПРОТОКОЛА ==================== */
  /* Должны совпадать с контроллером! */

#define IEC101_SLAVE_ADDR        1        /* Адрес контроллера (Link Address) */
#define IEC101_ADDR_LEN          1        /* Длина адреса канала: 1 или 2 байта */
#define IEC101_COT_SIZE          1        /* Длина COT: 1 или 2 байта */
#define IEC101_CA                1        /* Общий адрес ASDU (Common Address) */
#define IEC101_CA_SIZE           1        /* Длина CA: 1 или 2 байта */
#define IEC101_IOA_SIZE          1        /* Длина IOA: 1, 2 или 3 байта */

/* Последовательный порт */
#define IEC101_SERIAL_DEV        "/dev/ttyS0"
#define IEC101_UART_BAUDRATE     9600
#define IEC101_UART_PARITY       'N'      /* 'N', 'O', 'E' */
#define IEC101_UART_STOPBITS     1

/* Таймауты и интервалы, мс */
#define IEC101_T0_TIMEOUT_MS     500
#define IEC101_POLL_INTERVAL_MS  500

/* ==================== ТИПЫ СОБЫТИЙ ==================== */

  typedef enum {
    IEC101_EVT_DI = 1,          /* M_SP_NA_1 — дискретный вход */
    IEC101_EVT_AI = 9,          /* M_ME_NA_1 — нормализованное значение */
    IEC101_EVT_AI_FLOAT = 13    /* M_ME_NC_1 — значение с плавающей точкой (float) */
  } iec101_evt_type_t;

  typedef struct {
    iec101_evt_type_t type;
    uint8_t  cot;        /* Cause of Transmission */
    uint32_t ioa;        /* Information Object Address */
    int16_t  value;      /* Для DI: 0/1; для AI (Type 9): int16 */
    float    fvalue;     /* Для AI (Type 13): float */
    uint8_t  qds;        /* Quality Descriptor (для AI) */
  } iec101_event_t;


  /* Callback вызывается из потока клиента при получении данных.
   * Не блокировать! Копировать данные и обрабатывать в своём потоке. */
  typedef void (*iec101_callback_t)(const iec101_event_t* evt, void* user_data);

  /* ==================== API ==================== */

  /* Запуск клиента в отдельном потоке.
   * cb — опционально (может быть NULL), user_data — передаётся в cb.
   * Возврат: 0 при успехе, -1 при ошибке. */
  int  iec101_client_start(iec101_callback_t cb, void* user_data);

  /* Остановка клиента (блокирующая, ждёт завершения потока). */
  void iec101_client_stop(void);

  /* Проверка, запущен ли клиент. */
  bool iec101_client_is_running(void);

#ifdef __cplusplus
}
#endif

#endif /* IEC101_CLIENT_H */
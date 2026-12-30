#include "iec101.h"
#include <string.h>
#include <time.h>

/* ============================================================================
 * Часы реального времени (epoch ms)
 * ============================================================================
 * g_epoch_ms — счётчик миллисекунд с 01.01.1970 00:00:00 UTC.
 * Инкрементируется в iec101_tick_1ms() из SysTick_Handler (1 кГц).
 * Тип volatile — чтобы компилятор не кэшировал значение в регистре.
 * 64-битный, т.к. 32 бита переполняются через ~49.7 суток.
 */
static volatile uint64_t g_epoch_ms = 0;

/* Флаг достоверности часов:
 * 0 — часы не синхронизированы (в метке времени выставляется бит IV=1);
 * 1 — время было установлено мастером командой C_CS_NA_1 (Type 103). */
static volatile uint8_t  g_time_synced = 0;

/* Вызывается каждую миллисекунду из SysTick_Handler.
 * Просто инкремент — должен быть максимально коротким, т.к. ISR. */
void iec101_tick_1ms(void) {
  g_epoch_ms++;
}

/* Возвращает 1, если время уже было установлено мастером, иначе 0.
 * Используется при формировании меток времени: если 0 — ставим бит IV. */
uint8_t iec101_is_time_synced(void) {
  return g_time_synced;
}

/* Атомарное чтение 64-битного счётчика на 32-битном ядре Cortex-M4.
 * На 32-битном ядре чтение uint64_t — две инструкции LDR, между ними
 * может произойти прерывание и инкремент, поэтому критическая секция. */
uint64_t iec101_get_time_ms(void) {
  __disable_irq();
  uint64_t t = g_epoch_ms;
  __enable_irq();
  return t;
}

/* Атомарная установка нового времени при получении команды синхронизации.
 * Также выставляет флаг g_time_synced = 1 — часы стали достоверными. */
static void set_time_ms(uint64_t new_ms) {
  __disable_irq();
  g_epoch_ms = new_ms;
  g_time_synced = 1;
  __enable_irq();
}

/* ============================================================================
 * CP56Time2a — 7-байтовый формат времени МЭК 60870-5-101
 * ============================================================================
 * Структура (байты 0..6):
 *   [0..1] — миллисекунды внутри минуты (0..59999), little-endian
 *   [2]    — минуты (биты 0..5), бит 7 = IV (invalid)
 *   [3]    — часы (биты 0..4)
 *   [4]    — день месяца (биты 0..4)
 *   [5]    — месяц (биты 0..3), 1..12
 *   [6]    — год (биты 0..6), 0..99 => 2000..2099
 *
 * Возвращает миллисекунды Unix epoch (UTC).
 * Внимание: mktime() использует локальную таймзону. Для UTC нужно
 * либо timegm(), либо настроить TZ=UTC в среде. Здесь предполагается,
 * что mktime() даёт UTC (или таймзона не важна для отладки).
 */
static uint64_t parse_cp56time2a(const uint8_t *p) {
  /* Байты 0..1: общее число миллисекунд внутри минуты (0..59999) */
  uint16_t ms_total = (uint16_t)p[0] | ((uint16_t)p[1] << 8);

  struct tm t;
  memset(&t, 0, sizeof(t));
  t.tm_sec  = ms_total / 1000;          /* Секунды (0..59) */
  t.tm_min  = p[2] & 0x3F;              /* Минуты (0..59) */
  t.tm_hour = p[3] & 0x1F;              /* Часы (0..23) */
  t.tm_mday = p[4] & 0x1F;              /* День месяца (1..31) */
  t.tm_mon  = (p[5] & 0x0F) - 1;        /* Месяц в struct tm отсчитывается от 0 (0..11) */
  t.tm_year = (p[6] & 0x7F) + 100;      /* Год в struct tm отсчитывается от 1900 (2000 - 1900 = 100) */

  /* Перевод даты/времени в секунды Unix timestamp */
  time_t sec = mktime(&t);
  return ((uint64_t)sec * 1000ULL) + (ms_total % 1000);
}

/* ============================================================================
 * Очередь событий (спорадических данных)
 * ============================================================================
 * Кольцевой буфер. События возникают при изменении DI/AI и отдаются
 * мастеру по запросу Class 1 (FC=0x0A) или Class 2 (FC=0x0B).
 * При переполнении самое старое событие вытесняется (tail++).
 */
typedef struct {
  uint8_t  kind;     /* 0 = DI, 1 = AI */
  uint16_t ioa;      /* Information Object Address */
  uint8_t  value;    /* Значение DI (0/1), для AI не используется */
  float    fvalue;   /* Значение AI (float), для DI не используется */
  uint32_t ts;       /* Время события: секунды */
  uint16_t msec;     /* Миллисекунды (сейчас всегда 0) */
} EventRecord;

static EventRecord evt_queue[IEC101_QUEUE_SIZE];
static uint16_t evt_head = 0;   /* Индекс записи (куда пишем) */
static uint16_t evt_tail = 0;   /* Индекс чтения (откуда читаем) */
static uint16_t evt_count = 0;  /* Текущее число событий в очереди */

/* ============================================================================
 * Состояние точек данных
 * ============================================================================
 * di_state[i] — текущее значение DI с IOA = i+1 (адреса 1..16).
 * ai_state[i] — текущее значение AI с IOA = IEC101_AI_IOA_START + i (101..108).
 */
static uint8_t di_state[IEC101_DI_COUNT] = {0};
static float   ai_state[IEC101_AI_COUNT] = {0.0f};

#define IEC101_AI_IOA_START  101  /* Адреса AI: 101..108 */

/* Состояние общего опроса (GI):
 * 0 = нет активного GI
 * 1 = нужно отправить ACT_CON (COT=7)
 * 2 = нужно отправить снимок DI M_SP_NA_1 (COT=20)
 * 3 = нужно отправить снимок AI M_ME_NC_1 (COT=20)
 * 4 = нужно отправить ACT_TERM (COT=10)
 * Шаги выполняются по одному на каждый запрос Class 1 — так мастер
 * успевает принять каждый кадр и подтвердить его. */
static uint8_t gi_step = 0;

/* Время в секундах (инкрементируется в SysTick_Handler или в tick_1s).
 * Используется для меток времени событий. */
volatile uint32_t g_seconds = 0;

/* LCG вместо rand(): детерминированный генератор, не тянет libc.
 * rng_state инициализируется в iec101_init() значением SysTick->VAL. */
static uint32_t rng_state = 12345;
static uint32_t my_rand(void) {
  rng_state = rng_state * 1103515245 + 12345;
  return (rng_state >> 16) & 0x7FFF;
}

/* Проверка наличия данных 1-го класса.
 * Возвращает 0x20 (бит ACD в управляющем байте FT1.2), если есть
 * активный GI или непустая очередь событий. Мастер по этому биту
 * понимает, что нужно запросить Class 1. */
static uint8_t has_class1_data(void) {
  return (gi_step > 0 || evt_count > 0) ? 0x20 : 0x00;
}

/* ============================================================================
 * Помощники сборки ASDU
 * ============================================================================
 * Все функции пишут в массив a по индексу *i и увеличивают *i.
 * Размеры полей берутся из iec101.h (IEC101_COT_SIZE, CA_SIZE, IOA_SIZE).
 */
static void put_cot(uint8_t *a, int *i, uint8_t cot) {
  a[(*i)++] = cot;
  if (IEC101_COT_SIZE == 2) a[(*i)++] = 0x00;  /* Старший байт COT */
}
static void put_ca(uint8_t *a, int *i) {
  a[(*i)++] = IEC101_CA & 0xFF;
  if (IEC101_CA_SIZE == 2) a[(*i)++] = (IEC101_CA >> 8) & 0xFF;
}
static void put_ioa(uint8_t *a, int *i, uint32_t ioa) {
  a[(*i)++] = ioa & 0xFF;
  if (IEC101_IOA_SIZE >= 2) a[(*i)++] = (ioa >> 8) & 0xFF;
  if (IEC101_IOA_SIZE >= 3) a[(*i)++] = (ioa >> 16) & 0xFF;
}

/* Обёртка ASDU в переменный кадр FT1.2 (0x68 ... 0x16).
 * Формат: 68 L L 68 C A CS 16
 *   L  — длина (1 + LINK_ADDR_SIZE + alen)
 *   C  — управляющий байт: FC в младших 4 битах + ACD (0x20) если есть Class 1
 *   A  — адрес звена (LINK_ADDR), 1 или 2 байта
 *   CS — контрольная сумма: сумма байтов от C до конца ASDU (без 68/L/L/68)
 * Возвращает длину готового кадра. */
static int wrap_ft12(uint8_t *frame, const uint8_t *asdu, int alen, uint8_t fc) {
  int f = 0;
  int L = 1 + IEC101_LINK_ADDR_SIZE + alen;
  uint8_t ctrl = (fc & 0x0F) | has_class1_data(); /* Автоматически добавляем ACD */

  frame[f++] = 0x68;
  frame[f++] = (uint8_t)L;
  frame[f++] = (uint8_t)L;
  frame[f++] = 0x68;
  frame[f++] = ctrl;
  frame[f++] = IEC101_LINK_ADDR & 0xFF;
  if (IEC101_LINK_ADDR_SIZE >= 2) frame[f++] = (IEC101_LINK_ADDR >> 8) & 0xFF;
  memcpy(&frame[f], asdu, alen); f += alen;

  uint8_t cs = 0;
  for (int k = 4; k < f; k++) cs += frame[k];
  frame[f++] = cs;
  frame[f++] = 0x16;
  return f;
}

/* Сборка фиксированного кадра FT1.2 (0x10 ... 0x16).
 * Формат: 10 C A CS 16
 *   C  — FC в младших 4 битах + ACD (0x20) если есть Class 1
 *   A  — адрес звена
 *   CS — сумма байтов от C до A
 * Возвращает длину кадра. */
static int build_fixed_resp(uint8_t *buf, uint8_t fc) {
  int i = 0;
  uint8_t ctrl = (fc & 0x0F) | has_class1_data(); /* Автоматически добавляем ACD */

  buf[i++] = 0x10;
  buf[i++] = ctrl;
  buf[i++] = IEC101_LINK_ADDR & 0xFF;
  if (IEC101_LINK_ADDR_SIZE >= 2) buf[i++] = (IEC101_LINK_ADDR >> 8) & 0xFF;

  uint8_t cs = 0;
  for (int k = 1; k < i; k++) cs += buf[k];
  buf[i++] = cs;
  buf[i++] = 0x16;
  return i;
}

/* Публикация события AI в очередь.
 * При переполнении вытесняется самое старое событие (evt_tail++). */
static void push_event_ai(uint16_t ioa, float fvalue) {
  if (evt_count >= IEC101_QUEUE_SIZE) {
    evt_tail = (evt_tail + 1) % IEC101_QUEUE_SIZE;
    evt_count--;
  }
  EventRecord *e = &evt_queue[evt_head];
  e->kind = 1; /* 1 = AI */
  e->ioa = ioa;
  e->value = 0;
  e->fvalue = fvalue;
  e->ts = g_seconds;
  e->msec = 0;
  evt_head = (evt_head + 1) % IEC101_QUEUE_SIZE;
  evt_count++;
}

/* Запись float в ASDU в little-endian (IEEE 754, 4 байта).
 * M_ME_NC_1 (Type 13) использует именно такой формат. */
static void put_float(uint8_t *a, int *i, float val) {
  uint32_t raw;
  memcpy(&raw, &val, sizeof(float));
  a[(*i)++] = raw & 0xFF;
  a[(*i)++] = (raw >> 8) & 0xFF;
  a[(*i)++] = (raw >> 16) & 0xFF;
  a[(*i)++] = (raw >> 24) & 0xFF;
}

/* Публикация события DI в очередь.
 * Аналогично push_event_ai, но kind=0 и заполняется value. */
static void push_event_di(uint16_t ioa, uint8_t value) {
  if (evt_count >= IEC101_QUEUE_SIZE) {
    evt_tail = (evt_tail + 1) % IEC101_QUEUE_SIZE;
    evt_count--;
  }
  EventRecord *e = &evt_queue[evt_head];
  e->kind = 0;
  e->ioa = ioa;
  e->value = value;
  e->fvalue = 0;
  e->ts = g_seconds;
  e->msec = 0;
  evt_head = (evt_head + 1) % IEC101_QUEUE_SIZE;
  evt_count++;
}

/* ============================================================================
 * Обработчики запросов мастера
 * ========================================================================== */

/* FC=0x00 Reset remote link — подтверждаем фиксированным ACK.
 * Заодно сбрасываем состояние GI. */
static void send_reset_confirm(void) {
  static uint8_t resp[8];
  gi_step = 0;
  int rl = build_fixed_resp(resp, 0x00); /* ACK */
  iec101_send_dma(resp, rl);
}

/* FC=0x09 Request status of link — отвечаем Status of link (FC=0x0B). */
static void send_status_link(void) {
  static uint8_t resp[8];
  int rl = build_fixed_resp(resp, 0x0B); /* Status of link */
  iec101_send_dma(resp, rl);
}

/* Одиночный байт 0xE5 — подтверждение приёма команды без ASDU.
 * Используется для C_IC_NA_1 (GI) и C_CS_NA_1 (синхронизация). */
static void send_ack_e5(void) {
  static uint8_t ack = 0xE5;
  iec101_send_dma(&ack, 1);
}

/* FC=0x09 NACK: Requested data not available — нет данных для Class 1/2. */
static void send_no_data(void) {
  static uint8_t resp[8];
  int rl = build_fixed_resp(resp, 0x09); /* NACK */
  iec101_send_dma(resp, rl);
}

/* Class 1: пошаговая отдача общего опроса (GI) или событий из очереди.
 * Вызывается на FC=0x0A (Request user data class 1) и на FC=0x0B,
 * если есть данные 1-го класса.
 *
 * Логика GI (gi_step):
 *   1 -> ACT_CON (COT=7), Type 100, IOA=0, QOI=0x14 (общий опрос)
 *   2 -> снимок DI (Type 1, COT=20), все IEC101_DI_COUNT точек
 *   3 -> снимок AI (Type 13, COT=20), все IEC101_AI_COUNT точек
 *   4 -> ACT_TERM (COT=10), Type 100, IOA=0, QOI=0x14
 * Каждый шаг отправляет один кадр и переводит gi_step на следующий.
 * Мастер запрашивает Class 1 повторно, пока не получит ACT_TERM.
 *
 * Если GI не активен — отдаём события из очереди одним кадром
 * (до 14 штук одного типа: DI или AI). Тип определяется по первому
 * событию; события другого типа остаются на следующий запрос. */
static void respond_class1(void) {
  static uint8_t frame[320];
  uint8_t asdu[300];
  int a = 0, len = 0;

  /* Шаг 1 GI: Подтверждение активации ACT_CON (COT=7) */
  if (gi_step == 1) {
    gi_step = 2;
    asdu[a++] = 0x64;              /* Type 100 = C_IC_NA_1 */
    asdu[a++] = 0x01;              /* VSQ: 1 объект */
    put_cot(asdu, &a, 0x07);       /* COT = 7 (Activation Confirmation) */
    put_ca(asdu, &a);
    put_ioa(asdu, &a, 0);          /* IOA = 0 */
    asdu[a++] = 0x14;              /* QOI = 20 (общий опрос) */
    len = wrap_ft12(frame, asdu, a, 0x08);
    iec101_send_dma(frame, len);
    return;
  }

  /* Шаг 2 GI: Снимок всех DI (Type 1: M_SP_NA_1, COT=20) */
  if (gi_step == 2) {
    gi_step = 3;
    asdu[a++] = 0x01;              /* Type 1 = M_SP_NA_1 */
    asdu[a++] = IEC101_DI_COUNT;   /* VSQ: число объектов */
    put_cot(asdu, &a, 0x14);       /* COT = 20 (Interrogated by station) */
    put_ca(asdu, &a);
    for (int i = 0; i < IEC101_DI_COUNT; i++) {
      put_ioa(asdu, &a, i + 1);    /* IOA = 1..16 */
      asdu[a++] = di_state[i] & 0x01; /* SIQ: только бит SPI, остальное 0 */
    }
    len = wrap_ft12(frame, asdu, a, 0x08);
    iec101_send_dma(frame, len);
    return;
  }

  /* Шаг 3 GI: Снимок всех AI (Type 13: M_ME_NC_1, COT=20) */
  if (gi_step == 3) {
    gi_step = 4;
    asdu[a++] = 0x0D;              /* Type 13 = M_ME_NC_1 (Float) */
    asdu[a++] = IEC101_AI_COUNT;   /* VSQ: число объектов */
    put_cot(asdu, &a, 0x14);       /* COT = 20 (Interrogated by station) */
    put_ca(asdu, &a);
    for (int i = 0; i < IEC101_AI_COUNT; i++) {
      put_ioa(asdu, &a, IEC101_AI_IOA_START + i); /* IOA = 101..108 */
      put_float(asdu, &a, ai_state[i]);           /* 4 байта float LE */
      asdu[a++] = 0x00;            /* QDS: 0 = valid, no overflow */
    }
    len = wrap_ft12(frame, asdu, a, 0x08);
    iec101_send_dma(frame, len);
    return;
  }

  /* Шаг 4 GI: Завершение активации ACT_TERM (COT=10) */
  if (gi_step == 4) {
    gi_step = 0;
    asdu[a++] = 0x64;              /* Type 100 = C_IC_NA_1 */
    asdu[a++] = 0x01;
    put_cot(asdu, &a, 0x0A);       /* COT = 10 (Activation Termination) */
    put_ca(asdu, &a);
    put_ioa(asdu, &a, 0);
    asdu[a++] = 0x14;              /* QOI = 20 */
    len = wrap_ft12(frame, asdu, a, 0x08);
    iec101_send_dma(frame, len);
    return;
  }

  /* Очередь спорадических событий */
  if (evt_count == 0) {
    send_no_data();
    return;
  }

  uint8_t target_kind = evt_queue[evt_tail].kind;
  EventRecord batch[16];
  int cnt = 0;
  /* Берем события только одного типа (DI или AI), до 14 шт. в кадре.
   * 14 — запас, чтобы кадр гарантированно влез в буфер frame[320]
   * при IOA_SIZE=3 и максимальном размере ASDU. */
  while (cnt < 14 && evt_count > 0 && evt_queue[evt_tail].kind == target_kind) {
    batch[cnt++] = evt_queue[evt_tail];
    evt_tail = (evt_tail + 1) % IEC101_QUEUE_SIZE;
    evt_count--;
  }

  if (target_kind == 0) {
    asdu[a++] = 0x01;              /* M_SP_NA_1 */
    asdu[a++] = (uint8_t)cnt;      /* VSQ: число объектов */
    put_cot(asdu, &a, 0x03);       /* COT = 3 (Spontaneous) */
    put_ca(asdu, &a);
    for (int i = 0; i < cnt; i++) {
      put_ioa(asdu, &a, batch[i].ioa);
      asdu[a++] = batch[i].value & 0x01;
    }
  } else {
    asdu[a++] = 0x0D;              /* M_ME_NC_1 */
    asdu[a++] = (uint8_t)cnt;
    put_cot(asdu, &a, 0x03);       /* COT = 3 (Spontaneous) */
    put_ca(asdu, &a);
    for (int i = 0; i < cnt; i++) {
      put_ioa(asdu, &a, batch[i].ioa);
      put_float(asdu, &a, batch[i].fvalue);
      asdu[a++] = 0x00;            /* QDS = Good */
    }
  }

  len = wrap_ft12(frame, asdu, a, 0x08);
  iec101_send_dma(frame, len);
}

/* Ответ на неизвестный тип ASDU — COT=44 (Unknown type identification).
 * Эхо: возвращаем тот же Type ID, VSQ=1, COT=44, CA, IOA из запроса.
 * Нужно, чтобы мастер понял, что тип не поддерживается. */
static void respond_unknown_type(uint8_t *buf, uint16_t len) {
  int asdu_pos = 5 + IEC101_LINK_ADDR_SIZE;
  if (len <= asdu_pos) return;

  uint8_t type = buf[asdu_pos];
  int ioa_pos = asdu_pos + 2 + IEC101_COT_SIZE + IEC101_CA_SIZE;

  uint32_t ioa = 0;
  if (len >= ioa_pos + 1) ioa |= buf[ioa_pos];
  if (len >= ioa_pos + 2 && IEC101_IOA_SIZE >= 2) ioa |= ((uint32_t)buf[ioa_pos + 1] << 8);
  if (len >= ioa_pos + 3 && IEC101_IOA_SIZE >= 3) ioa |= ((uint32_t)buf[ioa_pos + 2] << 16);

  static uint8_t frame[80];
  uint8_t asdu[64];
  int a = 0;
  asdu[a++] = type;
  asdu[a++] = 0x01;
  put_cot(asdu, &a, 0x2C);         /* COT = 44 */
  put_ca(asdu, &a);
  put_ioa(asdu, &a, ioa);

  int flen = wrap_ft12(frame, asdu, a, 0x08);
  iec101_send_dma(frame, flen);
}

/* ============================================================================
 * Парсер FT1.2
 * ============================================================================
 * Принимает либо фиксированный кадр (0x10 ... 0x16), либо переменный
 * (0x68 L L 68 ... 0x16). Проверяет только базовую структуру;
 * контрольная сумма и адрес звена не проверяются (можно добавить).
 */
void iec101_parse_frame(uint8_t *buf, uint16_t len)
{
  if (len < (4 + IEC101_LINK_ADDR_SIZE)) return;

  /* Фиксированные кадры (0x10) */
  if (buf[0] == 0x10)
  {
    uint8_t fc = buf[1] & 0x0F;
    if (buf[1] & 0x40)   /* PRM = 1 (кадр от мастера) */
    {
      switch (fc)
      {
      case 0x00: send_reset_confirm(); break; /* Reset remote link */
      case 0x02: send_ack_e5(); break;        /* Test procedure */
      case 0x09: send_status_link(); break;   /* Request status of link */
      case 0x0A: respond_class1(); break;     /* Request user data class 1 */
      case 0x0B:                              /* Request user data class 2 */
        /* Если есть данные 1-го класса, отдаем их или сообщаем об этом */
        if (has_class1_data()) respond_class1();
        else send_no_data();
        break;
      default: break;
      }
    }
    return;
  }

  /* Переменные кадры (0x68) */
  if (buf[0] != 0x68) return;
  if (buf[1] != buf[2] || buf[3] != 0x68) return;

  int asdu_pos = 5 + IEC101_LINK_ADDR_SIZE;
  if (len <= asdu_pos) return;

  uint8_t type = buf[asdu_pos];

  switch (type)
  {
  case 100: /* General Interrogation (C_IC_NA_1) */
    evt_head = evt_tail = evt_count = 0; /* Очищаем старую очередь при общем опросе */
    gi_step = 1;                         /* Ставим GI в очередь на отправку */
    send_ack_e5();                       /* Подтверждаем прием команды (0xE5) */
    break;

  case 103: /* Clock Synchronization (C_CS_NA_1 — синхронизация времени) */
    {
      /* Вычисляем смещение до начала 7-байтового поля CP56Time2a:
       * Type(1) + VSQ(1) + COT + CA + IOA */
      int cp56_pos = asdu_pos + 2 + IEC101_COT_SIZE
        + IEC101_CA_SIZE + IEC101_IOA_SIZE;

      /* Проверяем, что кадр содержит все 7 байт времени */
      if (len >= cp56_pos + 7)
      {
        /* 1. Распаковываем время из пакета и обновляем системные часы контроллера */
        uint64_t synced_ms = parse_cp56time2a(&buf[cp56_pos]);
        set_time_ms(synced_ms);

        /* 2. Формируем ответное подтверждение активации (ACT_CON, COT = 7) */
        static uint8_t frame[80];
        uint8_t asdu[64];
        int a = 0;
        asdu[a++] = 0x67;        /* Type ID = 103 (0x67) */
        asdu[a++] = 0x01;        /* VSQ = 1 */
        put_cot(asdu, &a, 0x07); /* COT = 7 (Activation Confirmation) */
        put_ca(asdu, &a);
        put_ioa(asdu, &a, 0);

        /* Возвращаем принятые 7 байт времени обратно мастеру
         * (требование стандарта МЭК 101: мастер проверяет, что время
         * принято без искажений). */
        memcpy(&asdu[a], &buf[cp56_pos], 7);
        a += 7;

        int flen = wrap_ft12(frame, asdu, a, 0x08);
        iec101_send_dma(frame, flen);
      }
      break;
    }

  default:
    respond_unknown_type(buf, len);
    break;
  }
}

/* ============================================================================
 * Тик раз в секунду — симуляция изменения DI/AI
 * ============================================================================
 * Вызывается из основного цикла или таймера с частотой 1 Гц.
 * Защита от повторного входа по g_seconds: если секунда не сменилась,
 * ничего не делаем.
 *
 * Вероятности:
 *   DI — 15% на точку за тик => в среднем ~2.4 события/с на 16 точек.
 *   AI — 20% на точку за тик, шаг ±1.0 (дискретно по 0.1) => ~1.6 события/с.
 * Если идёт GI — симуляцию не трогаем, чтобы снимок был стабильным.
 */
void iec101_tick_1s(void) {
    static uint32_t last = 0;
    if (g_seconds == last) return;
    last = g_seconds;

    if (gi_step > 0) return;

    /* Симуляция DI */
    for (int i = 0; i < IEC101_DI_COUNT; i++) {
        if ((my_rand() % 100) < 15) {
            di_state[i] ^= 0x01;
            push_event_di((uint16_t)(i + 1), di_state[i]);
        }
    }

    /* Симуляция AI */
    for (int i = 0; i < IEC101_AI_COUNT; i++) {
        if ((my_rand() % 100) < 20) {
            float delta = ((int)(my_rand() % 21) - 10) * 0.1f; /* -1.0 .. +1.0 */
            ai_state[i] += delta;
            push_event_ai((uint16_t)(IEC101_AI_IOA_START + i), ai_state[i]);
        }
    }
}

/* ============================================================================
 * Инициализация
 * ============================================================================
 * - Перемешивает rng_state значением SysTick->VAL (немного энтропии).
 * - Заполняет DI случайными 0/1.
 * - Задаёт AI начальные значения 220.0, 221.0, ... (похоже на температуру).
 * Вызывать один раз после старта системы, до iec101_parse_frame().
 */
void iec101_init(void) {
    rng_state ^= SysTick->VAL;

    for (int i = 0; i < IEC101_DI_COUNT; i++) {
        di_state[i] = my_rand() & 0x01;
    }
    for (int i = 0; i < IEC101_AI_COUNT; i++) {
        ai_state[i] = 220.0f + (float)i; /* Начальные значения 220.0, 221.0 ... */
    }
}
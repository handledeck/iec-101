#include "iec101.h"
#include <string.h>
#include <time.h>

/* Счётчик миллисекунд с 01.01.1970 00:00:00 UTC */
static volatile uint64_t g_epoch_ms = 0;
/* Флаг достоверности часов: 0 — часы не синхронизированы (установится бит IV=1 в метке времени) */
static volatile uint8_t  g_time_synced = 0;

/* Вызывается каждую миллисекунду из SysTick_Handler */
void iec101_tick_1ms(void) {
  g_epoch_ms++;
}

/* Возвращает 1, если время уже было установлено мастером, иначе 0 */
uint8_t iec101_is_time_synced(void) {
  return g_time_synced;
}

/* Атомарное чтение 64-битного счётчика времени на 32-битном ядре Cortex-M4 */
uint64_t iec101_get_time_ms(void) {
  __disable_irq();
  uint64_t t = g_epoch_ms;
  __enable_irq();
  return t;
}

/* Атомарная установка нового времени при получении команды синхронизации */
static void set_time_ms(uint64_t new_ms) {
  __disable_irq();
  g_epoch_ms = new_ms;
  g_time_synced = 1;
  __enable_irq();
}

/* Преобразование 7-байтового формата CP56Time2a в миллисекунды с 1970 года (UTC) */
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


/* ======================= Очередь событий ======================= */
typedef struct {
  uint8_t  kind;     /* 0 = DI, 1 = AI */
  uint16_t ioa;
  uint8_t  value;
  float    fvalue;
  uint32_t ts;
  uint16_t msec;
} EventRecord;

static EventRecord evt_queue[IEC101_QUEUE_SIZE];
static uint16_t evt_head = 0, evt_tail = 0, evt_count = 0;

/* ======================= Состояние ======================= */
/* ======================= Состояние ======================= */
static uint8_t di_state[IEC101_DI_COUNT] = {0};
static float   ai_state[IEC101_AI_COUNT] = {0.0f};

#define IEC101_AI_IOA_START  101  /* Адреса AI: 101..108 */


/* Состояние общего опроса (GI):
0 = нет активного GI
1 = нужно отправить ACT_CON (COT=7)
2 = нужно отправить снимок DI M_SP_NA_1 (COT=20)
3 = нужно отправить ACT_TERM (COT=10) */
static uint8_t gi_step = 0;

/* Время (инкрементируется в SysTick_Handler) */
volatile uint32_t g_seconds = 0;

/* LCG вместо rand() */
static uint32_t rng_state = 12345;
static uint32_t my_rand(void) {
  rng_state = rng_state * 1103515245 + 12345;
  return (rng_state >> 16) & 0x7FFF;
}

/* Проверка наличия данных 1-го класса (для бита ACD = 0x20) */
static uint8_t has_class1_data(void) {
  return (gi_step > 0 || evt_count > 0) ? 0x20 : 0x00;
}

/* ======================= Помощники ASDU ======================= */
static void put_cot(uint8_t *a, int *i, uint8_t cot) {
  a[(*i)++] = cot;
  if (IEC101_COT_SIZE == 2) a[(*i)++] = 0x00;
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

static void put_float(uint8_t *a, int *i, float val) {
  uint32_t raw;
  memcpy(&raw, &val, sizeof(float));
  a[(*i)++] = raw & 0xFF;
  a[(*i)++] = (raw >> 8) & 0xFF;
  a[(*i)++] = (raw >> 16) & 0xFF;
  a[(*i)++] = (raw >> 24) & 0xFF;
}


/* ======================= Очередь событий ======================= */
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

/* ======================= Обработчики ======================= */
static void send_reset_confirm(void) {
  static uint8_t resp[8];
  gi_step = 0;
  int rl = build_fixed_resp(resp, 0x00); /* ACK */
  iec101_send_dma(resp, rl);
}

static void send_status_link(void) {
  static uint8_t resp[8];
  int rl = build_fixed_resp(resp, 0x0B); /* Status of link */
  iec101_send_dma(resp, rl);
}

static void send_ack_e5(void) {
  static uint8_t ack = 0xE5;
  iec101_send_dma(&ack, 1);
}

static void send_no_data(void) {
  static uint8_t resp[8];
  int rl = build_fixed_resp(resp, 0x09); /* NACK: Requested data not available */
  iec101_send_dma(resp, rl);
}

/* Class 1: Пошаговая отдача общего опроса (GI) или DI-событий из очереди */
static void respond_class1(void) {
  static uint8_t frame[320];
  uint8_t asdu[300];
  int a = 0, len = 0;
  
  /* Шаг 1 GI: Подтверждение активации ACT_CON (COT=7) */
  if (gi_step == 1) {
    gi_step = 2;
    asdu[a++] = 0x64;
    asdu[a++] = 0x01;
    put_cot(asdu, &a, 0x07);
    put_ca(asdu, &a);
    put_ioa(asdu, &a, 0);
    asdu[a++] = 0x14;
    len = wrap_ft12(frame, asdu, a, 0x08);
    iec101_send_dma(frame, len);
    return;
  }
  
  /* Шаг 2 GI: Снимок всех DI (Type 1: M_SP_NA_1, COT=20) */
  if (gi_step == 2) {
    gi_step = 3;
    asdu[a++] = 0x01;
    asdu[a++] = IEC101_DI_COUNT;
    put_cot(asdu, &a, 0x14);
    put_ca(asdu, &a);
    for (int i = 0; i < IEC101_DI_COUNT; i++) {
      put_ioa(asdu, &a, i + 1);
      asdu[a++] = di_state[i] & 0x01;
    }
    len = wrap_ft12(frame, asdu, a, 0x08);
    iec101_send_dma(frame, len);
    return;
  }

  /* Шаг 3 GI: Снимок всех AI (Type 13: M_ME_NC_1, COT=20) */
  if (gi_step == 3) {
    gi_step = 4;
    asdu[a++] = 0x0D;            /* Type 13: M_ME_NC_1 (Float) */
    asdu[a++] = IEC101_AI_COUNT;
    put_cot(asdu, &a, 0x14);     /* COT = 20 (Inrogen) */
    put_ca(asdu, &a);
    for (int i = 0; i < IEC101_AI_COUNT; i++) {
      put_ioa(asdu, &a, IEC101_AI_IOA_START + i);
      put_float(asdu, &a, ai_state[i]);
      asdu[a++] = 0x00;          /* QDS (Quality descriptor: Valid) */
    }
    len = wrap_ft12(frame, asdu, a, 0x08);
    iec101_send_dma(frame, len);
    return;
  }
  
  /* Шаг 4 GI: Завершение активации ACT_TERM (COT=10) */
  if (gi_step == 4) {
    gi_step = 0;
    asdu[a++] = 0x64;
    asdu[a++] = 0x01;
    put_cot(asdu, &a, 0x0A);
    put_ca(asdu, &a);
    put_ioa(asdu, &a, 0);
    asdu[a++] = 0x14;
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
  /* Берем события только одного типа (DI или AI), до 14 шт. в кадре */
  while (cnt < 14 && evt_count > 0 && evt_queue[evt_tail].kind == target_kind) {
    batch[cnt++] = evt_queue[evt_tail];
    evt_tail = (evt_tail + 1) % IEC101_QUEUE_SIZE;
    evt_count--;
  }
  
  if (target_kind == 0) {
    asdu[a++] = 0x01;          /* M_SP_NA_1 */
    asdu[a++] = (uint8_t)cnt;
    put_cot(asdu, &a, 0x03);   /* COT = 3 (Spontaneous) */
    put_ca(asdu, &a);
    for (int i = 0; i < cnt; i++) {
      put_ioa(asdu, &a, batch[i].ioa);
      asdu[a++] = batch[i].value & 0x01;
    }
  } else {
    asdu[a++] = 0x0D;          /* M_ME_NC_1 */
    asdu[a++] = (uint8_t)cnt;
    put_cot(asdu, &a, 0x03);   /* COT = 3 (Spontaneous) */
    put_ca(asdu, &a);
    for (int i = 0; i < cnt; i++) {
      put_ioa(asdu, &a, batch[i].ioa);
      put_float(asdu, &a, batch[i].fvalue);
      asdu[a++] = 0x00;        /* QDS = Good */
    }
  }
  
  len = wrap_ft12(frame, asdu, a, 0x08);
  iec101_send_dma(frame, len);
}

/* Неизвестный тип ASDU — COT=44 */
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
  put_cot(asdu, &a, 0x2C);       /* COT = 44 */
  put_ca(asdu, &a);
  put_ioa(asdu, &a, ioa);
  
  int flen = wrap_ft12(frame, asdu, a, 0x08);
  iec101_send_dma(frame, flen);
}

/* ======================= Парсер FT1.2 ======================= */
void iec101_parse_frame(uint8_t *buf, uint16_t len)
{
  if (len < (4 + IEC101_LINK_ADDR_SIZE)) return;
  
  /* Фиксированные кадры (0x10) */
  if (buf[0] == 0x10)
  {
    uint8_t fc = buf[1] & 0x0F;
    if (buf[1] & 0x40)   /* PRM = 1 */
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
      /* Вычисляем смещение до начала 7-байтового поля CP56Time2a */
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

        /* Возвращаем принятые 7 байт времени обратно мастеру (требование стандарта МЭК 101) */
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

//* ======================= Тик раз в секунду ======================= */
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

void iec101_init(void) {
    rng_state ^= SysTick->VAL;

    for (int i = 0; i < IEC101_DI_COUNT; i++) {
        di_state[i] = my_rand() & 0x01;
    }
    for (int i = 0; i < IEC101_AI_COUNT; i++) {
        ai_state[i] = 220.0f + (float)i; /* Начальные значения 220.0, 221.0 ... */
    }
}



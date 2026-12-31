#include "iec101.h"
#include <string.h>
#include <time.h>

/* ============================================================================
 * Критические секции (единственная платформенная часть).
 * Cortex-M: запрет/разрешение прерываний.
 * Для другого ядра — заменить тело этих двух функций.
 * ========================================================================== */
static inline void iec101_enter_critical(void) {
  __asm volatile ("cpsid i" ::: "memory");
}
static inline void iec101_exit_critical(void) {
  __asm volatile ("cpsie i" ::: "memory");
}

/* Callback'и */
static iec101_send_fn      s_send      = 0;
static iec101_time_sync_fn s_time_sync = 0;

/* ============================================================================
 * CP56Time2a
 * ========================================================================== */
static uint64_t parse_cp56time2a(const uint8_t *p) {
  uint16_t ms_total = (uint16_t)p[0] | ((uint16_t)p[1] << 8);

  struct tm t;
  memset(&t, 0, sizeof(t));
  t.tm_sec  = ms_total / 1000;
  t.tm_min  = p[2] & 0x3F;
  t.tm_hour = p[3] & 0x1F;
  t.tm_mday = p[4] & 0x1F;
  t.tm_mon  = (p[5] & 0x0F) - 1;
  t.tm_year = (p[6] & 0x7F) + 100;

  time_t sec = mktime(&t);
  return ((uint64_t)sec * 1000ULL) + (ms_total % 1000);
}

/* ============================================================================
 * Очередь событий
 * ========================================================================== */
typedef struct {
  uint8_t  kind;     /* 0 = DI, 1 = AI */
  uint16_t ioa;
  uint8_t  value;
  float    fvalue;
  uint64_t ts_ms;    /* метка времени события, epoch ms */
} EventRecord;

static EventRecord evt_queue[IEC101_QUEUE_SIZE];
static uint16_t evt_head = 0;
static uint16_t evt_tail = 0;
static uint16_t evt_count = 0;

/* ============================================================================
 * Состояние точек данных (снимок для GI)
 * ========================================================================== */
static uint8_t di_state[IEC101_DI_COUNT] = {0};
static float   ai_state[IEC101_AI_COUNT] = {0.0f};

#define IEC101_AI_IOA_START  101

static uint8_t gi_step = 0;

/* ============================================================================
 * Публикация данных из приложения
 * ========================================================================== */
static void push_event(uint8_t kind, uint16_t ioa, uint8_t value,
                       float fvalue, uint64_t ts_ms) {
  if (evt_count >= IEC101_QUEUE_SIZE) {
    evt_tail = (evt_tail + 1) % IEC101_QUEUE_SIZE;
    evt_count--;
  }
  EventRecord *e = &evt_queue[evt_head];
  e->kind   = kind;
  e->ioa    = ioa;
  e->value  = value;
  e->fvalue = fvalue;
  e->ts_ms  = ts_ms;
  evt_head = (evt_head + 1) % IEC101_QUEUE_SIZE;
  evt_count++;
}

void iec101_push_di(uint16_t ioa, uint8_t value, uint64_t timestamp_ms) {
  if (ioa >= 1 && ioa <= IEC101_DI_COUNT) {
    di_state[ioa - 1] = value & 0x01;
  }
  push_event(0, ioa, value & 0x01, 0.0f, timestamp_ms);
}

void iec101_push_ai(uint16_t ioa, float value, uint64_t timestamp_ms) {
  if (ioa >= IEC101_AI_IOA_START &&
      ioa < IEC101_AI_IOA_START + IEC101_AI_COUNT) {
    ai_state[ioa - IEC101_AI_IOA_START] = value;
  }
  push_event(1, ioa, 0, value, timestamp_ms);
}

/* ============================================================================
 * Помощники сборки ASDU
 * ========================================================================== */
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

static uint8_t has_class1_data(void) {
  return (gi_step > 0 || evt_count > 0) ? 0x20 : 0x00;
}

static int wrap_ft12(uint8_t *frame, const uint8_t *asdu, int alen, uint8_t fc) {
  int f = 0;
  int L = 1 + IEC101_LINK_ADDR_SIZE + alen;
  uint8_t ctrl = (fc & 0x0F) | has_class1_data();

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
  uint8_t ctrl = (fc & 0x0F) | has_class1_data();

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

static void put_float(uint8_t *a, int *i, float val) {
  uint32_t raw;
  memcpy(&raw, &val, sizeof(float));
  a[(*i)++] = raw & 0xFF;
  a[(*i)++] = (raw >> 8) & 0xFF;
  a[(*i)++] = (raw >> 16) & 0xFF;
  a[(*i)++] = (raw >> 24) & 0xFF;
}

/* ============================================================================
 * Отправка
 * ========================================================================== */
static void send_frame(const uint8_t *buf, uint16_t len) {
  if (s_send) s_send(buf, len);
}

/* ============================================================================
 * Обработчики запросов мастера
 * ========================================================================== */
static void send_reset_confirm(void) {
  static uint8_t resp[8];
  gi_step = 0;
  int rl = build_fixed_resp(resp, 0x00);
  send_frame(resp, rl);
}

static void send_status_link(void) {
  static uint8_t resp[8];
  int rl = build_fixed_resp(resp, 0x0B);
  send_frame(resp, rl);
}

static void send_ack_e5(void) {
  static const uint8_t ack = 0xE5;
  send_frame(&ack, 1);
}

static void send_no_data(void) {
  static uint8_t resp[8];
  int rl = build_fixed_resp(resp, 0x09);
  send_frame(resp, rl);
}

static void respond_class1(void) {
  static uint8_t frame[320];
  uint8_t asdu[300];
  int a = 0, len = 0;

  if (gi_step == 1) {
    gi_step = 2;
    asdu[a++] = 0x64;
    asdu[a++] = 0x01;
    put_cot(asdu, &a, 0x07);
    put_ca(asdu, &a);
    put_ioa(asdu, &a, 0);
    asdu[a++] = 0x14;
    len = wrap_ft12(frame, asdu, a, 0x08);
    send_frame(frame, len);
    return;
  }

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
    send_frame(frame, len);
    return;
  }

  if (gi_step == 3) {
    gi_step = 4;
    asdu[a++] = 0x0D;
    asdu[a++] = IEC101_AI_COUNT;
    put_cot(asdu, &a, 0x14);
    put_ca(asdu, &a);
    for (int i = 0; i < IEC101_AI_COUNT; i++) {
      put_ioa(asdu, &a, IEC101_AI_IOA_START + i);
      put_float(asdu, &a, ai_state[i]);
      asdu[a++] = 0x00;
    }
    len = wrap_ft12(frame, asdu, a, 0x08);
    send_frame(frame, len);
    return;
  }

  if (gi_step == 4) {
    gi_step = 0;
    asdu[a++] = 0x64;
    asdu[a++] = 0x01;
    put_cot(asdu, &a, 0x0A);
    put_ca(asdu, &a);
    put_ioa(asdu, &a, 0);
    asdu[a++] = 0x14;
    len = wrap_ft12(frame, asdu, a, 0x08);
    send_frame(frame, len);
    return;
  }

  if (evt_count == 0) {
    send_no_data();
    return;
  }

  uint8_t target_kind = evt_queue[evt_tail].kind;
  EventRecord batch[16];
  int cnt = 0;
  while (cnt < 14 && evt_count > 0 && evt_queue[evt_tail].kind == target_kind) {
    batch[cnt++] = evt_queue[evt_tail];
    evt_tail = (evt_tail + 1) % IEC101_QUEUE_SIZE;
    evt_count--;
  }

  if (target_kind == 0) {
    asdu[a++] = 0x01;
    asdu[a++] = (uint8_t)cnt;
    put_cot(asdu, &a, 0x03);
    put_ca(asdu, &a);
    for (int i = 0; i < cnt; i++) {
      put_ioa(asdu, &a, batch[i].ioa);
      asdu[a++] = batch[i].value & 0x01;
    }
  } else {
    asdu[a++] = 0x0D;
    asdu[a++] = (uint8_t)cnt;
    put_cot(asdu, &a, 0x03);
    put_ca(asdu, &a);
    for (int i = 0; i < cnt; i++) {
      put_ioa(asdu, &a, batch[i].ioa);
      put_float(asdu, &a, batch[i].fvalue);
      asdu[a++] = 0x00;
    }
  }

  len = wrap_ft12(frame, asdu, a, 0x08);
  send_frame(frame, len);
}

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
  put_cot(asdu, &a, 0x2C);
  put_ca(asdu, &a);
  put_ioa(asdu, &a, ioa);

  int flen = wrap_ft12(frame, asdu, a, 0x08);
  send_frame(frame, flen);
}

/* ============================================================================
 * Парсер FT1.2
 * ========================================================================== */
void iec101_parse_frame(uint8_t *buf, uint16_t len)
{
  if (len < (4 + IEC101_LINK_ADDR_SIZE)) return;

  if (buf[0] == 0x10)
  {
    uint8_t fc = buf[1] & 0x0F;
    if (buf[1] & 0x40)
    {
      switch (fc)
      {
      case 0x00: send_reset_confirm(); break;
      case 0x02: send_ack_e5(); break;
      case 0x09: send_status_link(); break;
      case 0x0A: respond_class1(); break;
      case 0x0B:
        if (has_class1_data()) respond_class1();
        else send_no_data();
        break;
      default: break;
      }
    }
    return;
  }

  if (buf[0] != 0x68) return;
  if (buf[1] != buf[2] || buf[3] != 0x68) return;

  int asdu_pos = 5 + IEC101_LINK_ADDR_SIZE;
  if (len <= asdu_pos) return;

  uint8_t type = buf[asdu_pos];

  switch (type)
  {
  case 100:
    evt_head = evt_tail = evt_count = 0;
    gi_step = 1;
    send_ack_e5();
    break;

  case 103:
    {
      int cp56_pos = asdu_pos + 2 + IEC101_COT_SIZE
        + IEC101_CA_SIZE + IEC101_IOA_SIZE;

      if (len >= cp56_pos + 7)
      {
        uint64_t synced_ms = parse_cp56time2a(&buf[cp56_pos]);

        /* Передаём время приложению — оно решает, что делать */
        if (s_time_sync) s_time_sync(synced_ms);

        /* Ответ ACT_CON с эхом времени */
        static uint8_t frame[80];
        uint8_t asdu[64];
        int a = 0;
        asdu[a++] = 0x67;
        asdu[a++] = 0x01;
        put_cot(asdu, &a, 0x07);
        put_ca(asdu, &a);
        put_ioa(asdu, &a, 0);

        memcpy(&asdu[a], &buf[cp56_pos], 7);
        a += 7;

        int flen = wrap_ft12(frame, asdu, a, 0x08);
        send_frame(frame, flen);
      }
      break;
    }

  default:
    respond_unknown_type(buf, len);
    break;
  }
}

/* ============================================================================
 * Инициализация
 * ========================================================================== */
void iec101_init(iec101_send_fn send_fn, iec101_time_sync_fn time_sync_fn) {
  s_send      = send_fn;
  s_time_sync = time_sync_fn;
}
/* ============================================================
 *  iec101_client.c — клиент (мастер) МЭК 101, небалансный режим
 *  Платформа: Linux (Simcom), последовательный порт через termios
 *  Работает в отдельном потоке (pthread)
 * ============================================================ */

#define _POSIX_C_SOURCE 199309L
#define _DEFAULT_SOURCE

#include "iec101_client.h"

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <termios.h>
#include <poll.h>
#include <time.h>
#include <pthread.h>
#include <signal.h>

 /* ==================== ЛОКАЛЬНЫЕ НАСТРОЙКИ ==================== */

#define IEC101_RX_BUF_SIZE       320
#define IEC101_TX_BUF_SIZE       320

#define IEC101_ENABLE_M_SP_NA_1  1
#define IEC101_ENABLE_M_ME_NA_1  1

#define IEC101_DEBUG_ENABLE      1
#if IEC101_DEBUG_ENABLE
#define IEC101_LOG(fmt, ...)     printf("[IEC101] " fmt "\n", ##__VA_ARGS__)
#else
#define IEC101_LOG(fmt, ...)     ((void)0)
#endif

/* Callback и user_data — объявлены здесь, т.к. используются
 * в iec101_handle_asdu() ниже по файлу. */
static iec101_callback_t g_cb = NULL;
static void* g_user_data = NULL;

/* ==================== КАДРИРОВАНИЕ FT1.2 ==================== */

typedef enum {
  FT12_FRAME_NONE = 0,
  FT12_FRAME_SINGLE_E5,
  FT12_FRAME_FIXED,
  FT12_FRAME_VAR
} ft12_frame_type_t;

typedef struct {
  ft12_frame_type_t type;
  uint8_t  c;
  uint16_t addr;
  const uint8_t* asdu;
  uint16_t asdu_len;
} ft12_frame_t;

static uint16_t ft12_build_var(uint8_t* buf, uint8_t c, uint16_t addr,
  const uint8_t* asdu, uint16_t asdu_len)
{
  uint16_t pos = 0;
  buf[pos++] = 0x68;
  buf[pos++] = 0;
  buf[pos++] = 0;
  buf[pos++] = 0x68;
  buf[pos++] = c;

  buf[pos++] = (uint8_t)(addr & 0xFF);
  if (IEC101_ADDR_LEN >= 2) {
    buf[pos++] = (uint8_t)((addr >> 8) & 0xFF);
  }

  for (uint16_t i = 0; i < asdu_len; i++) {
    buf[pos++] = asdu[i];
  }

  uint8_t cs = 0;
  for (uint16_t i = 4; i < pos; i++) {
    cs += buf[i];
  }
  buf[pos++] = cs;
  buf[pos++] = 0x16;

  uint8_t l = (uint8_t)(pos - 7);
  buf[1] = l;
  buf[2] = l;
  return pos;
}

static uint16_t ft12_build_fixed(uint8_t* buf, uint8_t c, uint16_t addr)
{
  uint16_t pos = 0;
  buf[pos++] = 0x10;
  buf[pos++] = c;
  buf[pos++] = (uint8_t)(addr & 0xFF);
  if (IEC101_ADDR_LEN >= 2) {
    buf[pos++] = (uint8_t)((addr >> 8) & 0xFF);
  }

  uint8_t cs = 0;
  for (uint16_t i = 1; i < pos; i++) {
    cs += buf[i];
  }
  buf[pos++] = cs;
  buf[pos++] = 0x16;
  return pos;
}

static bool ft12_parse(const uint8_t* buf, uint16_t len, ft12_frame_t* out)
{
  memset(out, 0, sizeof(*out));

  if (len == 1 && buf[0] == 0xE5) {
    out->type = FT12_FRAME_SINGLE_E5;
    return true;
  }

  uint16_t fixed_len = 4 + IEC101_ADDR_LEN;
  if (len == fixed_len && buf[0] == 0x10 && buf[fixed_len - 1] == 0x16) {
    uint8_t cs = 0;
    for (uint16_t i = 1; i < fixed_len - 2; i++) {
      cs += buf[i];
    }
    if (cs != buf[fixed_len - 2]) return false;

    out->type = FT12_FRAME_FIXED;
    out->c = buf[1];
    out->addr = buf[2];
    if (IEC101_ADDR_LEN >= 2) {
      out->addr |= ((uint16_t)buf[3] << 8);
    }
    return true;
  }

  uint16_t min_var_len = 6 + 1 + IEC101_ADDR_LEN;
  if (len >= min_var_len && buf[0] == 0x68 && buf[3] == 0x68 && buf[len - 1] == 0x16) {
    uint8_t l = buf[1];
    if (l != buf[2]) return false;
    if (len != (uint16_t)(l + 6)) return false;

    uint8_t cs = 0;
    for (uint16_t i = 4; i < len - 2; i++) {
      cs += buf[i];
    }
    if (cs != buf[len - 2]) return false;

    out->type = FT12_FRAME_VAR;
    out->c = buf[4];
    out->addr = buf[5];
    if (IEC101_ADDR_LEN >= 2) {
      out->addr |= ((uint16_t)buf[6] << 8);
    }

    uint16_t asdu_offset = 5 + IEC101_ADDR_LEN;
    out->asdu = &buf[asdu_offset];
    out->asdu_len = (uint16_t)(l - 1 - IEC101_ADDR_LEN);
    return true;
  }

  return false;
}

/* ==================== РАЗБОР ASDU ==================== */

static uint32_t read_ioa(const uint8_t* p)
{
  uint32_t ioa = p[0];
  if (IEC101_IOA_SIZE >= 2) ioa |= ((uint32_t)p[1] << 8);
  if (IEC101_IOA_SIZE >= 3) ioa |= ((uint32_t)p[2] << 16);
  return ioa;
}

static void iec101_handle_asdu(const uint8_t* asdu, uint16_t len)
{
  uint16_t header_len = 2 + IEC101_COT_SIZE + IEC101_CA_SIZE;
  if (len < header_len) return;

  uint8_t type_id = asdu[0];
  uint8_t vsq = asdu[1];
  uint8_t cot = asdu[2] & 0x3F;
  uint16_t pos = header_len;

  switch (type_id) {
#if IEC101_ENABLE_M_SP_NA_1
  case 1: {
    uint8_t num = vsq & 0x7F;
    uint16_t elem_size = IEC101_IOA_SIZE + 1;
    for (uint8_t i = 0; i < num && (pos + elem_size) <= len; i++) {
      uint32_t ioa = read_ioa(&asdu[pos]);
      uint8_t  spi = asdu[pos + IEC101_IOA_SIZE] & 0x01;
      pos += elem_size;
      IEC101_LOG("M_SP_NA_1 (COT=%u) ioa=%lu val=%u",
        cot, (unsigned long)ioa, spi);

      iec101_event_t evt = {
        .type = IEC101_EVT_DI,
        .cot = cot,
        .ioa = ioa,
        .value = (int16_t)spi,
        .qds = 0
      };
      if (g_cb) g_cb(&evt, g_user_data);
    }
    break;
  }
#endif

#if IEC101_ENABLE_M_ME_NA_1
  case 9: {
    uint8_t num = vsq & 0x7F;
    uint16_t elem_size = IEC101_IOA_SIZE + 3;
    for (uint8_t i = 0; i < num && (pos + elem_size) <= len; i++) {
      uint32_t ioa = read_ioa(&asdu[pos]);
      const uint8_t* d = &asdu[pos + IEC101_IOA_SIZE];
      int16_t val = (int16_t)(d[0] | ((uint16_t)d[1] << 8));
      uint8_t qds = d[2];
      pos += elem_size;
      IEC101_LOG("M_ME_NA_1 (COT=%u) ioa=%lu val=%d qds=0x%02X",
        cot, (unsigned long)ioa, val, qds);

      iec101_event_t evt = {
        .type = IEC101_EVT_AI,
        .cot = cot,
        .ioa = ioa,
        .value = val,
        .qds = qds
      };
      if (g_cb) g_cb(&evt, g_user_data);
    }
    break;
  }
  case 13: {
    uint8_t num = vsq & 0x7F;
    uint16_t elem_size = IEC101_IOA_SIZE + 5; /* IOA + 4 байта float + 1 байт QDS */
    for (uint8_t i = 0; i < num && (pos + elem_size) <= len; i++) {
      uint32_t ioa = read_ioa(&asdu[pos]);
      const uint8_t* d = &asdu[pos + IEC101_IOA_SIZE];

      uint32_t raw = (uint32_t)d[0]
        | ((uint32_t)d[1] << 8)
        | ((uint32_t)d[2] << 16)
        | ((uint32_t)d[3] << 24);
      float fval;
      memcpy(&fval, &raw, sizeof(float));

      uint8_t qds = d[4];
      pos += elem_size;

      IEC101_LOG("M_ME_NC_1 (COT=%u) ioa=%lu val=%.2f qds=0x%02X",
        cot, (unsigned long)ioa, fval, qds);

      iec101_event_t evt = {
        .type = IEC101_EVT_AI_FLOAT,
        .cot = cot,
        .ioa = ioa,
        .value = 0,
        .fvalue = fval,
        .qds = qds
      };
      if (g_cb) g_cb(&evt, g_user_data);
    }
    break;
  }

#endif

  case 100:
    IEC101_LOG("General Interrogation status: COT=%u", cot);
    break;

  default:
    IEC101_LOG("ASDU type=%u COT=%u len=%u", type_id, cot, len);
    break;
  }
}

/* ==================== ДРАЙВЕР ПОРТА ==================== */

static int g_fd = -1;

static speed_t baud_to_speed(int baud)
{
  switch (baud) {
  case 1200:   return B1200;
  case 2400:   return B2400;
  case 4800:   return B4800;
  case 9600:   return B9600;
  case 19200:  return B19200;
  case 38400:  return B38400;
  case 57600:  return B57600;
  case 115200: return B115200;
  default:     return B9600;
  }
}

static void uart_init(void)
{
  g_fd = open(IEC101_SERIAL_DEV, O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (g_fd < 0) {
    perror("open serial");
    exit(1);
  }

  struct termios tio;
  if (tcgetattr(g_fd, &tio) != 0) {
    perror("tcgetattr");
    exit(1);
  }

  cfmakeraw(&tio);
  tio.c_cflag |= (CLOCAL | CREAD);
  tio.c_cflag &= ~CSIZE;
  tio.c_cflag |= CS8;
  tio.c_cflag &= ~CSTOPB;
  if (IEC101_UART_STOPBITS == 2)
    tio.c_cflag |= CSTOPB;

  tio.c_cflag &= ~(PARENB | PARODD);
  if (IEC101_UART_PARITY == 'E')
    tio.c_cflag |= PARENB;
  else if (IEC101_UART_PARITY == 'O')
    tio.c_cflag |= (PARENB | PARODD);

  tio.c_iflag &= ~(IXON | IXOFF | IXANY);
  tio.c_cc[VMIN] = 0;
  tio.c_cc[VTIME] = 0;

  cfsetispeed(&tio, baud_to_speed(IEC101_UART_BAUDRATE));
  cfsetospeed(&tio, baud_to_speed(IEC101_UART_BAUDRATE));

  if (tcsetattr(g_fd, TCSANOW, &tio) != 0) {
    perror("tcsetattr");
    exit(1);
  }
  tcflush(g_fd, TCIOFLUSH);
}

static void uart_send(const uint8_t* data, uint16_t len)
{
  uint16_t sent = 0;
  while (sent < len) {
    ssize_t n = write(g_fd, data + sent, len - sent);
    if (n < 0) {
      if (errno == EAGAIN || errno == EINTR) {
        usleep(1000);
        continue;
      }
      perror("write");
      return;
    }
    sent += (uint16_t)n;
  }
  tcdrain(g_fd);
}

static uint16_t uart_receive(uint8_t* buf, uint16_t max_len, uint32_t timeout_ms)
{
  uint16_t total = 0;
  uint16_t fixed_len = 4 + IEC101_ADDR_LEN;
  struct timespec start, now;
  clock_gettime(CLOCK_MONOTONIC, &start);

  while (total < max_len) {
    clock_gettime(CLOCK_MONOTONIC, &now);
    uint32_t elapsed = (uint32_t)((now.tv_sec - start.tv_sec) * 1000
      + (now.tv_nsec - start.tv_nsec) / 1000000);
    if (elapsed >= timeout_ms)
      break;

    uint32_t remain = timeout_ms - elapsed;
    struct pollfd pfd = { .fd = g_fd, .events = POLLIN };
    int pr = poll(&pfd, 1, (int)remain);
    if (pr <= 0)
      break;

    ssize_t n = read(g_fd, buf + total, max_len - total);
    if (n > 0) {
      total += (uint16_t)n;

      if (total == 1 && buf[0] == 0xE5)
        break;
      if (total >= fixed_len && buf[0] == 0x10 && buf[fixed_len - 1] == 0x16)
        break;
      if (total >= 6 && buf[0] == 0x68 && buf[3] == 0x68) {
        uint16_t need = (uint16_t)buf[1] + 6;
        if (total >= need && buf[need - 1] == 0x16)
          break;
      }
    }
    else if (n == 0) {
      break;
    }
  }
  return total;
}

static void uart_flush_rx(void)
{
  tcflush(g_fd, TCIFLUSH);
}

static void delay_ms(uint32_t ms)
{
  usleep(ms * 1000);
}

/* ==================== МАСТЕР ==================== */

static struct {
  uint8_t  rx_buf[IEC101_RX_BUF_SIZE];
  uint8_t  tx_buf[IEC101_TX_BUF_SIZE];
  uint8_t  fcb;
  uint16_t slave_addr;
} g;

static uint8_t make_c(uint8_t func_code, bool use_fcb)
{
  uint8_t c = 0x40;
  if (use_fcb) {
    c |= 0x10;
    if (g.fcb) c |= 0x20;
    g.fcb ^= 1;
  }
  c |= (func_code & 0x0F);
  return c;
}

static bool send_fixed_and_wait(uint8_t c, ft12_frame_t* resp)
{
  uint16_t len = ft12_build_fixed(g.tx_buf, c, g.slave_addr);
  uart_flush_rx();
  uart_send(g.tx_buf, len);
  uint16_t rlen = uart_receive(g.rx_buf, sizeof(g.rx_buf), IEC101_T0_TIMEOUT_MS);
  if (rlen == 0) {
    IEC101_LOG("timeout (c=0x%02X)", c);
    return false;
  }
  if (!ft12_parse(g.rx_buf, rlen, resp)) {
    IEC101_LOG("parse error (%u bytes)", rlen);
    return false;
  }
  if (resp->type != FT12_FRAME_SINGLE_E5 && resp->addr != g.slave_addr) {
    IEC101_LOG("wrong addr: expected %u, got %u", g.slave_addr, resp->addr);
    return false;
  }
  return true;
}

static bool send_asdu_and_wait(const uint8_t* asdu, uint16_t asdu_len, ft12_frame_t* resp)
{
  uint8_t c = make_c(0x03, true);
  uint16_t len = ft12_build_var(g.tx_buf, c, g.slave_addr, asdu, asdu_len);
  uart_flush_rx();
  uart_send(g.tx_buf, len);
  uint16_t rlen = uart_receive(g.rx_buf, sizeof(g.rx_buf), IEC101_T0_TIMEOUT_MS);
  if (rlen == 0) {
    IEC101_LOG("timeout on ASDU send");
    return false;
  }
  if (!ft12_parse(g.rx_buf, rlen, resp)) {
    IEC101_LOG("parse error on ASDU send");
    return false;
  }
  if (resp->type != FT12_FRAME_SINGLE_E5 && resp->addr != g.slave_addr) {
    IEC101_LOG("wrong addr: expected %u, got %u", g.slave_addr, resp->addr);
    return false;
  }
  return true;
}

static void send_general_interrogation(void)
{
  uint8_t asdu[16];
  uint16_t a = 0;
  asdu[a++] = 100;
  asdu[a++] = 1;
  asdu[a++] = 6;
  if (IEC101_COT_SIZE >= 2) asdu[a++] = 0;
  asdu[a++] = IEC101_CA & 0xFF;
  if (IEC101_CA_SIZE >= 2) asdu[a++] = (IEC101_CA >> 8) & 0xFF;
  asdu[a++] = 0;
  if (IEC101_IOA_SIZE >= 2) asdu[a++] = 0;
  if (IEC101_IOA_SIZE >= 3) asdu[a++] = 0;
  asdu[a++] = 20;

  ft12_frame_t resp;
  if (send_asdu_and_wait(asdu, a, &resp)) {
    IEC101_LOG("GI command sent, resp type=%d", resp.type);
    if (resp.type == FT12_FRAME_VAR && resp.asdu_len > 0) {
      iec101_handle_asdu(resp.asdu, resp.asdu_len);
    }
  }

  for (int i = 0; i < 64; i++) {
    ft12_frame_t r;
    uint8_t c = make_c(0x0A, true);
    if (!send_fixed_and_wait(c, &r)) break;
    if (r.type == FT12_FRAME_VAR && r.asdu_len > 0) {
      iec101_handle_asdu(r.asdu, r.asdu_len);
      uint16_t hdr = 2 + IEC101_COT_SIZE + IEC101_CA_SIZE;
      if (r.asdu_len >= hdr) {
        uint8_t tid = r.asdu[0];
        uint8_t cot = r.asdu[2] & 0x3F;
        if (tid == 100 && cot == 10) break;
      }
    }
    else if (r.type == FT12_FRAME_SINGLE_E5) {
      break;
    }
    else if (r.type == FT12_FRAME_FIXED) {
      if ((r.c & 0x20) == 0) break;
    }
    else {
      break;
    }
  }
}

static void iec101_master_poll(void)
{
  ft12_frame_t resp;
  uint8_t c = make_c(0x0B, true);
  if (!send_fixed_and_wait(c, &resp)) return;
  if (resp.type == FT12_FRAME_SINGLE_E5) {
    return;
  }
  bool acd = false;
  if (resp.type == FT12_FRAME_FIXED || resp.type == FT12_FRAME_VAR) {
    acd = (resp.c & 0x20) != 0;
  }
  if (resp.type == FT12_FRAME_VAR && resp.asdu_len > 0) {
    iec101_handle_asdu(resp.asdu, resp.asdu_len);
  }
  while (acd) {
    uint8_t c1 = make_c(0x0A, true);
    ft12_frame_t r2;
    if (!send_fixed_and_wait(c1, &r2)) break;
    if (r2.type == FT12_FRAME_VAR) {
      if (r2.asdu_len > 0) {
        iec101_handle_asdu(r2.asdu, r2.asdu_len);
      }
      acd = (r2.c & 0x20) != 0;
    }
    else if (r2.type == FT12_FRAME_FIXED) {
      acd = (r2.c & 0x20) != 0;
    }
    else {
      acd = false;
    }
  }
}

/* Отправка команды синхронизации часов контроллера (ASDU Type 103: C_CS_NA_1) */
static void send_clock_sync(void)
{
  /* 1. Получаем текущее системное время Linux с точностью до наносекунд */
  struct timespec ts;
  clock_gettime(CLOCK_REALTIME, &ts);

  /* 2. Переводим секунды в структуру даты/времени по UTC (стандарт для энергетики) */
  struct tm t;
  gmtime_r(&ts.tv_sec, &t);

  uint8_t asdu[24];
  uint16_t a = 0;

  /* 3. Заголовок ASDU */
  asdu[a++] = 103; /* Type ID = 103 (C_CS_NA_1 — команда синхронизации времени) */
  asdu[a++] = 1;   /* VSQ = 1 (один информационный объект в кадре) */
  asdu[a++] = 6;   /* COT = 6 (Activation — активация команды мастером) */
  if (IEC101_COT_SIZE >= 2) asdu[a++] = 0;

  /* Общий адрес станции (Common Address) */
  asdu[a++] = IEC101_CA & 0xFF;
  if (IEC101_CA_SIZE >= 2) asdu[a++] = (IEC101_CA >> 8) & 0xFF;

  /* Адрес информационного объекта (для системных команд всегда IOA = 0) */
  asdu[a++] = 0;
  if (IEC101_IOA_SIZE >= 2) asdu[a++] = 0;
  if (IEC101_IOA_SIZE >= 3) asdu[a++] = 0;

  /* 4. Упаковка времени в 7-байтовый формат CP56Time2a */
  /* Байты 0..1: миллисекунды с начала текущей минуты (0..59999) */
  uint16_t ms_total = (uint16_t)(t.tm_sec * 1000 + ts.tv_nsec / 1000000);
  asdu[a++] = ms_total & 0xFF;
  asdu[a++] = (ms_total >> 8) & 0xFF;

  /* Байт 2: минуты (0..59) в младших 6 битах; старший бит 7 (IV) = 0 (время достоверно) */
  asdu[a++] = t.tm_min & 0x3F;

  /* Байт 3: часы (0..23) в младших 5 битах; старший бит 7 (SU) = 0 (без летнего времени) */
  asdu[a++] = t.tm_hour & 0x1F;

  /* Байт 4: день месяца (1..31) в битах 0..4 и день недели (Пн=1..Вс=7) в битах 5..7 */
  uint8_t dow = (t.tm_wday == 0) ? 7 : t.tm_wday;
  asdu[a++] = (t.tm_mday & 0x1F) | ((dow & 0x07) << 5);

  /* Байт 5: месяц (1..12) в младших 4 битах */
  asdu[a++] = (t.tm_mon + 1) & 0x0F;

  /* Байт 6: год от 2000 (0..99) в младших 7 битах (tm_year хранит годы с 1900, поэтому вычитаем 100) */
  asdu[a++] = (t.tm_year - 100) & 0x7F;

  /* 5. Отправляем кадр в канал и ждём подтверждения от контроллера */
  ft12_frame_t resp;
  if (send_asdu_and_wait(asdu, a, &resp)) {
    IEC101_LOG("Clock sync sent (%04d-%02d-%02d %02d:%02d:%02d.%03u UTC), resp=%d",
      t.tm_year + 1900, t.tm_mon + 1, t.tm_mday,
      t.tm_hour, t.tm_min, t.tm_sec, (unsigned)(ms_total % 1000), resp.type);
  }
}


static void iec101_master_init(void)
{
  memset(&g, 0, sizeof(g));
  g.slave_addr = IEC101_SLAVE_ADDR;
  uart_init();
  IEC101_LOG("master init: dev=%s, slave=%u, addr_len=%d, baud=%d",
    IEC101_SERIAL_DEV, g.slave_addr, IEC101_ADDR_LEN, IEC101_UART_BAUDRATE);

  ft12_frame_t resp;
  /* Сброс канала связи (Reset Remote Link) */
  if (send_fixed_and_wait(make_c(0x00, false), &resp)) {
    IEC101_LOG("Reset link OK");
    g.fcb = 0;
  }
  delay_ms(50);

  /* Первичная синхронизация часов контроллера сразу после установки связи */
  send_clock_sync();
  delay_ms(50);

  /* Общий опрос состояния всех сигналов */
  send_general_interrogation();
}

/* ==================== ПОТОК ==================== */

static volatile sig_atomic_t g_running = 0;
static pthread_t g_thread;
static bool g_thread_started = false;

static void* iec101_thread_fn(void* arg)
{
  (void)arg;
  IEC101_LOG("thread started (tid=%lu)", (unsigned long)pthread_self());
  iec101_master_init();

  /* Запоминаем время последней синхронизации по монотонным часам (не зависят от перевода системного времени) */
  struct timespec last_sync, now;
  clock_gettime(CLOCK_MONOTONIC, &last_sync);

  while (g_running) {
    /* Опрос спорадических событий от контроллера */
    iec101_master_poll();

    /* Периодическая синхронизация времени каждые 3600 секунд (1 час) */
    clock_gettime(CLOCK_MONOTONIC, &now);
    if ((now.tv_sec - last_sync.tv_sec) >= 3600) {
      send_clock_sync();
      last_sync = now;
    }

    /* Пауза между циклами опроса (шаг 10 мс для быстрой реакции на остановку потока) */
    for (uint32_t i = 0; i < IEC101_POLL_INTERVAL_MS / 10 && g_running; i++) {
      delay_ms(10);
    }
  }

  IEC101_LOG("thread stopped");
  return NULL;
}

int iec101_client_start(iec101_callback_t cb, void* user_data)
{
  if (g_thread_started) return 0;
  g_cb = cb;
  g_user_data = user_data;
  g_running = 1;
  int rc = pthread_create(&g_thread, NULL, iec101_thread_fn, NULL);
  if (rc != 0) {
    fprintf(stderr, "pthread_create: %s\n", strerror(rc));
    g_running = 0;
    return -1;
  }
  g_thread_started = true;
  return 0;
}

void iec101_client_stop(void)
{
  if (!g_thread_started) return;
  g_running = 0;
  pthread_join(g_thread, NULL);
  g_thread_started = false;
  if (g_fd >= 0) {
    close(g_fd);
    g_fd = -1;
  }
}

bool iec101_client_is_running(void)
{
  return g_thread_started && g_running;
}
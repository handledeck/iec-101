/* ============================================================
 *  main.c — IEC101 client: одна общая таблица (DI + AI)
 *  в alt-screen, обновление на месте (как top)
 * ============================================================ */

#include "iec101_client.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <unistd.h>
#include <fcntl.h>
#include <stdatomic.h>

#define MAX_DI        64
#define MAX_AI        64
#define AI_IOA_START  101
#define REDRAW_MS     200

static volatile sig_atomic_t g_stop = 0;
static void on_signal(int sig) { (void)sig; g_stop = 1; }

typedef struct {
  atomic_int  valid;
  atomic_int  value;
  atomic_uint cot;
  atomic_int  qds;
  atomic_int  fvalue_x100;
} row_t;

static row_t g_di[MAX_DI];
static row_t g_ai[MAX_AI];
static atomic_int   g_di_max = 0;
static atomic_int   g_ai_max = 0;
static atomic_ulong g_evt_count = 0;

/* Callback: только обновляем состояние, ничего не печатаем */
static void on_event(const iec101_event_t* evt, void* user_data)
{
  (void)user_data;
  atomic_fetch_add(&g_evt_count, 1);

  if (evt->type == IEC101_EVT_DI) {
    if (evt->ioa >= MAX_DI) return;
    atomic_store(&g_di[evt->ioa].value, evt->value);
    atomic_store(&g_di[evt->ioa].qds, evt->qds);
    atomic_store(&g_di[evt->ioa].cot, evt->cot);
    atomic_store(&g_di[evt->ioa].valid, 1);
    int cur = atomic_load(&g_di_max);
    if ((int)evt->ioa + 1 > cur) atomic_store(&g_di_max, (int)evt->ioa + 1);
  }
  else if (evt->type == IEC101_EVT_AI_FLOAT) {
    int idx = (int)evt->ioa - AI_IOA_START;
    if (idx < 0 || idx >= MAX_AI) return;
    atomic_store(&g_ai[idx].fvalue_x100, (int)(evt->fvalue * 100.0f));
    atomic_store(&g_ai[idx].qds, evt->qds);
    atomic_store(&g_ai[idx].cot, evt->cot);
    atomic_store(&g_ai[idx].valid, 1);
    int cur = atomic_load(&g_ai_max);
    if (idx + 1 > cur) atomic_store(&g_ai_max, idx + 1);
  }
  else if (evt->type == IEC101_EVT_AI) {
    int idx = (int)evt->ioa - AI_IOA_START;
    if (idx < 0 || idx >= MAX_AI) return;
    atomic_store(&g_ai[idx].value, evt->value);
    atomic_store(&g_ai[idx].qds, evt->qds);
    atomic_store(&g_ai[idx].cot, evt->cot);
    atomic_store(&g_ai[idx].valid, 1);
    int cur = atomic_load(&g_ai_max);
    if (idx + 1 > cur) atomic_store(&g_ai_max, idx + 1);
  }
}

/* ---------- alt-screen ---------- */
static void screen_enter(FILE* out)
{
  fprintf(out, "\x1b[?1049h\x1b[?25l\x1b[?7l\x1b[2J\x1b[H");
  fflush(out);
}
static void screen_leave(FILE* out)
{
  fprintf(out, "\x1b[?7h\x1b[?25h\x1b[?1049l");
  fflush(out);
}

/* ---------- одна общая таблица ---------- */
static void redraw(FILE* out)
{
  fprintf(out, "\x1b[H");

  fprintf(out,
    "IEC101 client  events=%lu  (Ctrl+C to stop)\n"
    "-----------------------------------------------------------------\n",
    (unsigned long)atomic_load(&g_evt_count));

  fprintf(out,
    " TYPE  IOA     VAL    QDS  COT\n"
    "-----------------------------------------------------------------\n");

  /* DI */
  int dimax = atomic_load(&g_di_max);
  for (int i = 0; i < dimax && i < MAX_DI; i++) {
    if (!atomic_load(&g_di[i].valid)) continue;
    fprintf(out, "  DI   %3d  %7d  0x%02X  %3u\n",
      i,
      atomic_load(&g_di[i].value),
      atomic_load(&g_di[i].qds),
      atomic_load(&g_di[i].cot));
  }

  /* AI */
  int aimax = atomic_load(&g_ai_max);
  for (int i = 0; i < aimax && i < MAX_AI; i++) {
    if (!atomic_load(&g_ai[i].valid)) continue;
    float f = atomic_load(&g_ai[i].fvalue_x100) / 100.0f;
    fprintf(out, "  AI   %3d  %7.2f  0x%02X  %3u\n",
      AI_IOA_START + i,
      f,
      atomic_load(&g_ai[i].qds),
      atomic_load(&g_ai[i].cot));
  }

  fprintf(out, "\x1b[J");
  fflush(out);
}

int main(void)
{
  struct sigaction sa;
  memset(&sa, 0, sizeof(sa));
  sa.sa_handler = on_signal;
  sigaction(SIGINT, &sa, NULL);
  sigaction(SIGTERM, &sa, NULL);

  /* Уводим stdout библиотеки в /dev/null, чтобы её "[IEC101] ..."
   * не прокручивали alt-screen. Таблицу печатаем в out. */
  int real_stdout = dup(STDOUT_FILENO);
  int devnull = open("/dev/null", O_WRONLY);
  if (devnull >= 0) { dup2(devnull, STDOUT_FILENO); close(devnull); }
  FILE* out = fdopen(real_stdout, "w");
  if (!out) { fprintf(stderr, "fdopen failed\n"); return 1; }

  screen_enter(out);

  if (iec101_client_start(on_event, NULL) != 0) {
    screen_leave(out);
    fprintf(stderr, "failed to start IEC101 client\n");
    return 1;
  }

  while (!g_stop) {
    redraw(out);
    usleep(REDRAW_MS * 1000);
  }

  iec101_client_stop();
  screen_leave(out);
  fprintf(stdout, "Done.\n");
  return 0;
}
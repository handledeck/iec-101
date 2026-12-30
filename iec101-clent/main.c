/* ============================================================
 *  main.c — демонстрация использования iec101_client
 * ============================================================ */

#include "iec101_client.h"
#include <stdio.h>
#include <signal.h>
#include <unistd.h>
#include <string.h>

static volatile sig_atomic_t g_stop = 0;

static void on_signal(int sig)
{
  (void)sig;
  g_stop = 1;
}

/* Callback вызывается из потока клиента.
 * Не блокировать! Только копировать/логировать/складывать в очередь. */
static void on_event(const iec101_event_t* evt, void* user_data)
{
  (void)user_data;
  if (evt->type == IEC101_EVT_DI) {
    printf("[MAIN] DI ioa=%lu val=%d cot=%u\n",
      (unsigned long)evt->ioa, evt->value, evt->cot);
  }
  else if (evt->type == IEC101_EVT_AI) {
    printf("[MAIN] AI ioa=%lu val=%d qds=0x%02X cot=%u\n",
      (unsigned long)evt->ioa, evt->value, evt->qds, evt->cot);
  }
  else if (evt->type == IEC101_EVT_AI_FLOAT) {
    printf("[MAIN] AI(float) ioa=%lu val=%.2f qds=0x%02X cot=%u\n",
      (unsigned long)evt->ioa, evt->fvalue, evt->qds, evt->cot);
  }

}

int main(void)
{
  struct sigaction sa;
  memset(&sa, 0, sizeof(sa));
  sa.sa_handler = on_signal;
  sigaction(SIGINT, &sa, NULL);
  sigaction(SIGTERM, &sa, NULL);

  if (iec101_client_start(on_event, NULL) != 0) {
    fprintf(stderr, "failed to start IEC101 client\n");
    return 1;
  }

  printf("IEC101 client started. Press Ctrl+C to stop.\n");

  while (!g_stop) {
    pause();
  }

  printf("Stopping...\n");
  iec101_client_stop();
  printf("Done.\n");
  return 0;
}
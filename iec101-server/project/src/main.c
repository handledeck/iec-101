/* add user code begin Header */
/**
  **************************************************************************
  * @file     main.c
  * @brief    main program
  **************************************************************************
  * Copyright (c) 2025, Artery Technology, All rights reserved.
  **************************************************************************
  */
/* add user code end Header */

/* Includes ------------------------------------------------------------------*/
#include "at32f435_437_wk_config.h"
#include "wk_usart.h"
#include "wk_dma.h"
#include "wk_system.h"
#include "iec101.h"

/* private includes ----------------------------------------------------------*/
/* add user code begin private includes */

/* add user code end private includes */

/* private typedef -----------------------------------------------------------*/
/* add user code begin private typedef */

/* add user code end private typedef */

/* private define ------------------------------------------------------------*/
/* add user code begin private define */
#define RX_BUF_SIZE  512
#define TX_BUF_SIZE  64
/* add user code end private define */

/* private macro -------------------------------------------------------------*/
/* add user code begin private macro */

/* add user code end private macro */

/* private variables ---------------------------------------------------------*/
/* add user code begin private variables */
static uint8_t rx_buf[RX_BUF_SIZE];
static uint8_t tx_buf[TX_BUF_SIZE];

/* --- Симулятор (живёт только в main.c) --- */
static uint32_t sim_rng = 12345;
static uint32_t sim_rand(void) {
    sim_rng = sim_rng * 1103515245 + 12345;
    return (sim_rng >> 16) & 0x7FFF;
}

/* Приложение ведёт собственное время (epoch ms) */
static uint64_t sim_time_ms = 0;

/* Состояние симулируемых точек */
static uint8_t sim_di[IEC101_DI_COUNT];
static float   sim_ai[IEC101_AI_COUNT];
static int     sim_inited = 0;

/* add user code end private variables */

/* private function prototypes --------------------------------------------*/
/* add user code begin function prototypes */
void iec101_send_dma(uint8_t *buf, uint16_t len);
static void iec101_send_cb(const uint8_t *buf, uint16_t len);
static void on_time_sync(uint64_t new_time_ms);
static void simulate_init(void);
static void simulate_1s(void);
/* add user code end function prototypes */

/* private user code ---------------------------------------------------------*/
/* add user code begin 0 */

/* add user code end 0 */

/**
  * @brief main function.
  * @param  none
  * @retval none
  */
int main(void)
{
  /* add user code begin 1 */

  /* add user code end 1 */

  /* system clock config. */
  wk_system_clock_config();

  /* config periph clock. */
  wk_periph_clock_config();

  /* nvic config. */
  wk_nvic_config();

  /* timebase config. */
  wk_timebase_init();

  /* init usart1 function. */
  wk_usart1_init();

  /* DMA TX/RX: включаем DMA-запросы в USART1 */
  usart_dma_transmitter_enable(USART1, TRUE);
  usart_dma_receiver_enable(USART1, TRUE);

  /* DMAMUX: гибкая привязка USART1_TX/RX к каналам DMA1 */
  dmamux_enable(DMA1, TRUE);
  dmamux_init(DMA1MUX_CHANNEL2, DMAMUX_DMAREQ_ID_USART1_TX);
  dmamux_init(DMA1MUX_CHANNEL3, DMAMUX_DMAREQ_ID_USART1_RX);

  /* init dma1 channel2 (TX) */
  wk_dma1_channel2_init();

  /* init dma1 channel3 (RX) */
  wk_dma1_channel3_init();
  wk_dma_channel_config(DMA1_CHANNEL3,
                        (uint32_t)&USART1->dt,
                        (uint32_t)rx_buf,
                        RX_BUF_SIZE);
  dma_channel_enable(DMA1_CHANNEL3, TRUE);

  /* add user code begin 2 */
  usart_interrupt_enable(USART1, USART_IDLE_INT, TRUE);

  /* Инициализация модуля МЭК 101: передаём callback отправки и синхронизации */
  iec101_init(iec101_send_cb, on_time_sync);

  /* Инициализация симулятора */
  simulate_init();

  /* add user code end 2 */

  while(1)
  {
    /* add user code begin 3 */
    wk_delay_ms(200);

    /* Приложение само двигает своё время */
    sim_time_ms += 200;

    /* Симуляция: случайные изменения DI/AI и публикация в модуль */
    simulate_1s();
    /* add user code end 3 */
  }
}

/* add user code begin 4 */

/* Callback отправки: модуль просит отправить кадр — отправляем через DMA */
static void iec101_send_cb(const uint8_t *buf, uint16_t len)
{
  iec101_send_dma((uint8_t *)buf, len);
}

/* Callback синхронизации времени: мастер прислал C_CS_NA_1.
 * Приложение решает, что делать с новым временем. */
static void on_time_sync(uint64_t new_time_ms)
{
  /* Обновляем "системные" часы приложения */
  sim_time_ms = new_time_ms;
}

/* Инициализация симулятора */
static void simulate_init(void)
{
  for (int i = 0; i < IEC101_DI_COUNT; i++) {
    sim_di[i] = sim_rand() & 0x01;
  }
  for (int i = 0; i < IEC101_AI_COUNT; i++) {
    sim_ai[i] = 220.0f + (float)i;
  }
  sim_inited = 1;
  sim_time_ms = 0;
}

/* Симуляция раз в секунду:
 *   DI — 15% на точку => в среднем ~2.4 события/с
 *   AI — 20% на точку, шаг ±1.0 => ~1.6 события/с
 * Каждое изменение публикуется в модуль с текущей меткой времени. */
static void simulate_1s(void)
{
  if (!sim_inited) return;

  for (int i = 0; i < IEC101_DI_COUNT; i++) {
    if ((sim_rand() % 100) < 15) {
      sim_di[i] ^= 0x01;
      iec101_push_di((uint16_t)(i + 1), sim_di[i], sim_time_ms);
    }
  }

  for (int i = 0; i < IEC101_AI_COUNT; i++) {
    if ((sim_rand() % 100) < 20) {
      float delta = ((int)(sim_rand() % 21) - 10) * 0.1f;
      sim_ai[i] += delta;
      iec101_push_ai((uint16_t)(101 + i), sim_ai[i], sim_time_ms);
    }
  }
}

/* Отправка кадра через DMA */
void iec101_send_dma(uint8_t *buf, uint16_t len)
{
  if (len == 0) return;

  /* Ждём завершения, только если канал сейчас активно передаёт */
  if (DMA1_CHANNEL2->ctrl_bit.chen)
  {
    uint32_t timeout = 100000;
    while (dma_flag_get(DMA1_FDT2_FLAG) == RESET)
    {
      if (--timeout == 0) return;
    }
  }

  dma_flag_clear(DMA1_FDT2_FLAG);
  dma_channel_enable(DMA1_CHANNEL2, FALSE);

  DMA1_CHANNEL2->paddr = (uint32_t)&USART1->dt;
  DMA1_CHANNEL2->maddr = (uint32_t)buf;
  DMA1_CHANNEL2->dtcnt = len;

  dma_channel_enable(DMA1_CHANNEL2, TRUE);
}

/* Обработчик IDLE USART1: приняли кадр — отдаём в парсер */
void USART1_IRQHandler(void)
{
  if (usart_flag_get(USART1, USART_IDLEF_FLAG) != RESET)
  {
    /* 1. Сколько байт DMA успел принять */
    uint16_t remain = (uint16_t)dma_data_number_get(DMA1_CHANNEL3);
    uint16_t len = RX_BUF_SIZE - remain;

    /* 2. Перезапуск DMA-приёма на тот же буфер */
    dma_channel_enable(DMA1_CHANNEL3, FALSE);
    DMA1_CHANNEL3->maddr = (uint32_t)rx_buf;
    DMA1_CHANNEL3->dtcnt = RX_BUF_SIZE;
    dma_channel_enable(DMA1_CHANNEL3, TRUE);

    /* 3. Сброс IDLE: чтение STS, затем DT — обязательно! */
    volatile uint32_t temp;
    temp = USART1->sts;
    temp = USART1->dt;
    (void)temp;

    /* 4. Разбор кадра */
    if (len > 0)
    {
      iec101_parse_frame(rx_buf, len);
    }
  }
}

/* add user code end 4 */
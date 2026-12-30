/* add user code begin Header */
/**
  **************************************************************************
  * @file     main.c
  * @brief    main program
  **************************************************************************
  * Copyright (c) 2025, Artery Technology, All rights reserved.
  *
  * The software Board Support Package (BSP) that is made available to
  * download from Artery official website is the copyrighted work of Artery.
  * Artery authorizes customers to use, copy, and distribute the BSP
  * software and its related documentation for the purpose of design and
  * development in conjunction with Artery microcontrollers. Use of the
  * software is governed by this copyright notice and the following disclaimer.
  *
  * THIS SOFTWARE IS PROVIDED ON "AS IS" BASIS WITHOUT WARRANTIES,
  * GUARANTEES OR REPRESENTATIONS OF ANY KIND. ARTERY EXPRESSLY DISCLAIMS,
  * TO THE FULLEST EXTENT PERMITTED BY LAW, ALL EXPRESS, IMPLIED OR
  * STATUTORY OR OTHER WARRANTIES, GUARANTEES OR REPRESENTATIONS,
  * INCLUDING BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY,
  * FITNESS FOR A PARTICULAR PURPOSE, OR NON-INFRINGEMENT.
  *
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
extern volatile uint32_t g_seconds;
/* add user code end private variables */

/* private function prototypes --------------------------------------------*/
/* add user code begin function prototypes */
void iec101_send_dma(uint8_t *buf, uint16_t len);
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
 // wk_dma_channel_config(DMA1_CHANNEL2,
   //                     (uint32_t)&USART1->dt,
     //                   (uint32_t)tx_buf,
       //                 TX_BUF_SIZE);
  //dma_channel_enable(DMA1_CHANNEL2, TRUE);

  /* init dma1 channel3 (RX) */
  wk_dma1_channel3_init();
  wk_dma_channel_config(DMA1_CHANNEL3,
                        (uint32_t)&USART1->dt,
                        (uint32_t)rx_buf,
                        RX_BUF_SIZE);
  dma_channel_enable(DMA1_CHANNEL3, TRUE);

  /* add user code begin 2 */
  usart_interrupt_enable(USART1, USART_IDLE_INT, TRUE);
  iec101_init();
  
  /* add user code end 2 */

    while(1)
  {
    /* add user code begin 3 */
    wk_delay_ms(200); // Было 1000 — теперь обновление каждые 200 мс (5 раз в секунду)
    g_seconds++;
    iec101_tick_1s();
    /* add user code end 3 */
  }


}

/* add user code begin 4 */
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

        /* 4. Разбор кадра (только если есть данные) */
        if (len > 0)
        {
         // static const uint8_t resp[] = {0x10, 0x00, 0x01, 0x00, 0x01, 0x16}; // <--- ДОБАВЬТЕ static!
        //iec101_send_dma((uint8_t *)resp, sizeof(resp));
          iec101_parse_frame(rx_buf, len);
        }
    }
}
/* add user code end 4 */
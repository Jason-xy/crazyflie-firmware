/**
 *    ||          ____  _ __
 * +------+      / __ )(_) /_______________ _____  ___
 * | 0xBC |     / __  / / __/ ___/ ___/ __ `/_  / / _ \
 * +------+    / /_/ / / /_/ /__/ /  / /_/ / / /_/  __/
 *  ||  ||    /_____/_/\__/\___/_/   \__,_/ /___/\___/
 *
 * Crazyflie control firmware
 *
 * Copyright (C) 2011-2012 Bitcraze AB
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, in version 3.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program. If not, see <http://www.gnu.org/licenses/>.
 *
 * uart2.c - uart2 driver
 */
#include <string.h>

/*ST includes */
#include "stm32fxxx.h"

/*FreeRtos includes*/
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "debug.h"

#include "autoconf.h"
#include "config.h"
#include "nvic.h"
#include "uart2.h"
#include "cfassert.h"
#include "nvicconf.h"
#include "static_mem.h"
#include "log.h"

#define UART2_RX_RING_SIZE 256u
#define UART2_RX_RING_MASK (UART2_RX_RING_SIZE - 1u)
#define UART2_TX_DONE_TIMEOUT_MS 200u

static xSemaphoreHandle uartBusy;
static StaticSemaphore_t uartBusyBuffer;
static xSemaphoreHandle waitUntilSendDone;
static StaticSemaphore_t waitUntilSendDoneBuffer;
static xSemaphoreHandle txDoneSem;
static StaticSemaphore_t txDoneSemBuffer;

static bool isInit = false;

#ifndef CONFIG_MOTORS_ESC_PROTOCOL_DSHOT
static DMA_InitTypeDef DMA_InitStructureShare;
static uint8_t dmaBuffer[UART2_DMA_BUFFER_SIZE];
static bool    isUartDmaInitialized;
static uint32_t initialDMACount;
#endif

static uint8_t rxRing[UART2_RX_RING_SIZE];
static volatile uint32_t rxHead = 0;
static volatile uint32_t rxTail = 0;
static TaskHandle_t volatile rxWaitTask = NULL;
static volatile uint32_t rxWantedBytes = 1;

static uint16_t uart2OreCnt = 0;
static uint16_t uart2ErrCnt = 0;
static uint16_t uart2RxDrop = 0;
static uint16_t uart2RxHiWtr = 0;

static volatile size_t txSize = 0;
static volatile size_t txIdx = 0;
static uint8_t * volatile txBuffer = NULL;

#ifndef CONFIG_MOTORS_ESC_PROTOCOL_DSHOT
/**
  * Configures the UART DMA. Mainly used for FreeRTOS trace
  * data transfer.
  */
static void uart2DmaInit(void)
{
  NVIC_InitTypeDef NVIC_InitStructure;

  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA1, ENABLE);

  // USART TX DMA Channel Config
  DMA_InitStructureShare.DMA_PeripheralBaseAddr = (uint32_t)&UART2_TYPE->DR;
  DMA_InitStructureShare.DMA_Memory0BaseAddr = (uint32_t)dmaBuffer;
  DMA_InitStructureShare.DMA_MemoryInc = DMA_MemoryInc_Enable;
  DMA_InitStructureShare.DMA_MemoryBurst = DMA_MemoryBurst_Single;
  DMA_InitStructureShare.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;
  DMA_InitStructureShare.DMA_BufferSize = 0;
  DMA_InitStructureShare.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
  DMA_InitStructureShare.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
  DMA_InitStructureShare.DMA_PeripheralBurst = DMA_PeripheralBurst_Single;
  DMA_InitStructureShare.DMA_DIR = DMA_DIR_MemoryToPeripheral;
  DMA_InitStructureShare.DMA_Mode = DMA_Mode_Normal;
  DMA_InitStructureShare.DMA_FIFOMode = DMA_FIFOMode_Disable;
  DMA_InitStructureShare.DMA_FIFOThreshold = DMA_FIFOThreshold_1QuarterFull ;
  DMA_InitStructureShare.DMA_Channel = UART2_DMA_CH;
  DMA_InitStructureShare.DMA_Priority = DMA_Priority_Low;

  NVIC_InitStructure.NVIC_IRQChannel = UART2_DMA_IRQ;
  NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
  NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
  NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = NVIC_UART2_DMA_PRI;
  NVIC_Init(&NVIC_InitStructure);

  isUartDmaInitialized = true;
}
#endif

void uart2Init(const uint32_t baudrate)
{

  USART_InitTypeDef USART_InitStructure;
  GPIO_InitTypeDef GPIO_InitStructure;
  NVIC_InitTypeDef NVIC_InitStructure;

  // initialize the FreeRTOS structures first, to prevent null pointers in interrupts
  waitUntilSendDone = xSemaphoreCreateBinaryStatic(&waitUntilSendDoneBuffer); // initialized as blocking
  txDoneSem = xSemaphoreCreateBinaryStatic(&txDoneSemBuffer); // initialized as blocking
  uartBusy = xSemaphoreCreateBinaryStatic(&uartBusyBuffer); // initialized as blocking
  xSemaphoreGive(uartBusy); // but we give it because the uart isn't busy at initialization

  rxHead = 0;
  rxTail = 0;
  rxWaitTask = NULL;
  rxWantedBytes = 1;
  txIdx = 0;
  txSize = 0;
  txBuffer = NULL;

  /* Enable GPIO and USART clock */
  RCC_AHB1PeriphClockCmd(UART2_GPIO_PERIF, ENABLE);
  ENABLE_UART2_RCC(UART2_PERIF, ENABLE);

  /* Configure USART Rx as input floating */
  GPIO_InitStructure.GPIO_Pin   = UART2_GPIO_RX_PIN;
  GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
  GPIO_Init(UART2_GPIO_PORT, &GPIO_InitStructure);

  /* Configure USART Tx as alternate function */
  GPIO_InitStructure.GPIO_Pin   = UART2_GPIO_TX_PIN;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_25MHz;
  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
  GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;
  GPIO_Init(UART2_GPIO_PORT, &GPIO_InitStructure);

  //Map uart to alternate functions
  GPIO_PinAFConfig(UART2_GPIO_PORT, UART2_GPIO_AF_TX_PIN, UART2_GPIO_AF_TX);
  GPIO_PinAFConfig(UART2_GPIO_PORT, UART2_GPIO_AF_RX_PIN, UART2_GPIO_AF_RX);

  USART_InitStructure.USART_BaudRate            = baudrate;
  USART_InitStructure.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
  USART_InitStructure.USART_WordLength          = USART_WordLength_8b;
  USART_InitStructure.USART_StopBits            = USART_StopBits_1;
  USART_InitStructure.USART_Parity              = USART_Parity_No ;
  USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
  USART_Init(UART2_TYPE, &USART_InitStructure);

// Only initialize DMA when NOT using DSHOT (DSHOT motors conflict with UART2 DMA)
#ifndef CONFIG_MOTORS_ESC_PROTOCOL_DSHOT
  uart2DmaInit();
#endif

  // Enable UART and clear any residual status/data flags before enabling IRQs
  USART_Cmd(UART2_TYPE, ENABLE);
  (void)UART2_TYPE->SR;
  (void)UART2_TYPE->DR;
  NVIC_ClearPendingIRQ(UART2_IRQ);

  isInit = true;
  __DMB();

  // Configure RXNE + IDLE interrupts and NVIC last, after all state is ready
  NVIC_InitStructure.NVIC_IRQChannel = UART2_IRQ;
  NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
  NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
  NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = NVIC_UART2_PRI;
  NVIC_Init(&NVIC_InitStructure);

  USART_ITConfig(UART2_TYPE, USART_IT_RXNE, ENABLE);
  USART_ITConfig(UART2_TYPE, USART_IT_IDLE, ENABLE);
}

bool uart2Test(void)
{
  return isInit;
}

void uart2SendData(uint32_t size, uint8_t* data)
{
  if (!isInit || size == 0 || data == NULL)
    return;

  xSemaphoreTake(uartBusy, portMAX_DELAY);

  // Clear any stale completion token before arming TXE
  xSemaphoreTake(txDoneSem, 0);

  taskENTER_CRITICAL();
  txIdx = 0;
  txSize = size;
  txBuffer = data;
  __DMB();
  USART_ITConfig(UART2_TYPE, USART_IT_TXE, ENABLE);
  taskEXIT_CRITICAL();

  if (xSemaphoreTake(txDoneSem, M2T(UART2_TX_DONE_TIMEOUT_MS)) != pdTRUE) {
    taskENTER_CRITICAL();
    USART_ITConfig(UART2_TYPE, USART_IT_TXE, DISABLE);
    USART_ITConfig(UART2_TYPE, USART_IT_TC, DISABLE);
    txBuffer = NULL;
    txSize = 0;
    txIdx = 0;
    uart2ErrCnt++;
    taskEXIT_CRITICAL();
  }

  xSemaphoreGive(uartBusy);
}

void uart2SendDataDmaBlocking(uint32_t size, uint8_t* data)
{
#ifdef CONFIG_MOTORS_ESC_PROTOCOL_DSHOT
  // DMA disabled due to conflict with brushless motors, fall back to regular send
  uart2SendData(size, data);
#else
  if (isUartDmaInitialized)
  {
    xSemaphoreTake(uartBusy, portMAX_DELAY);
    // Wait for DMA to be free
    while(DMA_GetCmdStatus(UART2_DMA_STREAM) != DISABLE);
    //Copy data in DMA buffer
    memcpy(dmaBuffer, data, size);
    DMA_InitStructureShare.DMA_BufferSize = size;
    initialDMACount = size;
    // Init new DMA stream
    DMA_Init(UART2_DMA_STREAM, &DMA_InitStructureShare);
    // Enable the Transfer Complete interrupt
    DMA_ITConfig(UART2_DMA_STREAM, DMA_IT_TC, ENABLE);
    /* Enable USART DMA TX Requests */
    USART_DMACmd(UART2_TYPE, USART_DMAReq_Tx, ENABLE);
    /* Clear transfer complete */
    USART_ClearFlag(UART2_TYPE, USART_FLAG_TC);
    /* Enable DMA USART TX Stream */
    DMA_Cmd(UART2_DMA_STREAM, ENABLE);
    xSemaphoreTake(waitUntilSendDone, portMAX_DELAY);
    xSemaphoreGive(uartBusy);
  }
#endif
}

int uart2Putchar(int ch)
{
  uart2SendData(1, (uint8_t *)&ch);

  return (unsigned char)ch;
}

bool uart2GetCharWithTimeout(uint8_t *c, const uint32_t timeoutTicks)
{
  if (uart2GetDataWithTimeout(1, c, timeoutTicks) > 0)
  {
    return true;
  }

  *c = 0;
  return false;
}

bool uart2GetCharWithDefaultTimeout(uint8_t *c)
{
  return uart2GetCharWithTimeout(c, UART2_DATA_TIMEOUT_TICKS);
}

void uart2Getchar(char * ch)
{
  uart2GetData(1, (uint8_t*) ch);
}

static size_t uart2ReadRing(uint8_t *buffer, size_t maxLen)
{
  uint32_t head = rxHead;
  __DMB();
  uint32_t tail = rxTail;
  uint32_t avail = head - tail;
  if (avail == 0) {
    return 0;
  }
  size_t toRead = (avail < maxLen) ? (size_t)avail : maxLen;
  for (size_t i = 0; i < toRead; i++) {
    buffer[i] = rxRing[(tail + i) & UART2_RX_RING_MASK];
  }
  __DMB();
  rxTail = tail + (uint32_t)toRead;
  return toRead;
}

static int uart2GetDataInternal(size_t size, uint8_t *buffer, const TickType_t timeoutTicks, const bool waitForever)
{
  if (!isInit || size == 0 || buffer == NULL) {
    return 0;
  }
  size_t received = uart2ReadRing(buffer, size);
  if (received >= size || (!waitForever && timeoutTicks == 0)) {
    return (int)received;
  }

  const TickType_t startTick = xTaskGetTickCount();
  const TaskHandle_t self = xTaskGetCurrentTaskHandle();
  ulTaskNotifyTake(pdTRUE, 0);

  while (received < size) {
    size_t n = uart2ReadRing(&buffer[received], size - received);
    if (n > 0) {
      received += n;
      continue;
    }

    TickType_t remTicks = portMAX_DELAY;
    if (!waitForever) {
      TickType_t elapsed = xTaskGetTickCount() - startTick;
      if (elapsed >= timeoutTicks) {
        break;
      }
      remTicks = timeoutTicks - elapsed;
    }

    size_t remaining = size - received;
    rxWantedBytes = (remaining < (UART2_RX_RING_SIZE / 2u))
                      ? (uint32_t)remaining
                      : (UART2_RX_RING_SIZE / 2u);
    __DMB();
    rxWaitTask = self;
    __DMB();

    // Re-check ring occupancy after publishing waiter/threshold to prevent missed wakeup
    if ((rxHead - rxTail) > 0) {
      continue;
    }
    ulTaskNotifyTake(pdTRUE, remTicks);
  }

  rxWaitTask = NULL;
  __DMB();
  ulTaskNotifyTake(pdTRUE, 0);
  return (int)received;
}

int uart2GetDataWithTimeout(size_t size, uint8_t * buffer, const uint32_t timeoutTicks) {
  return uart2GetDataInternal(size, buffer, timeoutTicks, timeoutTicks == portMAX_DELAY);
}

int uart2GetData(size_t size, uint8_t * buffer) {
  return uart2GetDataInternal(size, buffer, portMAX_DELAY, true);
}

bool uart2DidOverrun() {
  return uart2OreCnt > 0;
}

#ifndef CONFIG_MOTORS_ESC_PROTOCOL_DSHOT
void __attribute__((used)) DMA1_Stream6_IRQHandler(void)
{
  portBASE_TYPE xHigherPriorityTaskWoken = pdFALSE;

  // Stop and cleanup DMA stream
  DMA_ITConfig(UART2_DMA_STREAM, DMA_IT_TC, DISABLE);
  DMA_ClearITPendingBit(UART2_DMA_STREAM, UART2_DMA_FLAG_TCIF);
  USART_DMACmd(UART2_TYPE, USART_DMAReq_Tx, DISABLE);
  DMA_Cmd(UART2_DMA_STREAM, DISABLE);

  xSemaphoreGiveFromISR(waitUntilSendDone, &xHigherPriorityTaskWoken);
  portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}
#endif

void __attribute__((used)) USART2_IRQHandler(void)
{
  BaseType_t xHigherPriorityTaskWoken = pdFALSE;
  uint16_t sr = UART2_TYPE->SR;

  if ((sr & (USART_FLAG_RXNE | USART_FLAG_ORE | USART_FLAG_FE |
             USART_FLAG_NE | USART_FLAG_PE | USART_FLAG_IDLE)) != 0) {
    // RM0090: single SR read followed by single DR read clears RXNE/ORE/FE/NE/PE/IDLE
    uint8_t dr = (uint8_t)(UART2_TYPE->DR & 0x00FFu);

    if ((sr & USART_FLAG_ORE) != 0) {
      uart2OreCnt++;
    }
    if ((sr & (USART_FLAG_FE | USART_FLAG_NE | USART_FLAG_PE)) != 0) {
      uart2ErrCnt++;
    }

    if ((sr & USART_FLAG_RXNE) != 0 && (sr & (USART_FLAG_FE | USART_FLAG_PE)) == 0) {
      uint32_t head = rxHead;
      uint32_t used = head - rxTail;
      if (used < UART2_RX_RING_SIZE) {
        rxRing[head & UART2_RX_RING_MASK] = dr;
        __DMB();
        rxHead = head + 1u;
        used++;
        if (used > uart2RxHiWtr) {
          uart2RxHiWtr = (uint16_t)used;
        }
      } else {
        uart2RxDrop++;
      }
    }

    TaskHandle_t waiter = rxWaitTask;
    if (waiter != NULL) {
      uint32_t used = rxHead - rxTail;
      uint32_t wanted = rxWantedBytes;
      if (((sr & USART_FLAG_IDLE) != 0 && used > 0) || used >= wanted) {
        vTaskNotifyGiveFromISR(waiter, &xHigherPriorityTaskWoken);
      }
    }
  }

  if ((sr & USART_FLAG_TXE) != 0 && (UART2_TYPE->CR1 & USART_CR1_TXEIE) != 0) {
    uint8_t *buf = txBuffer;
    if (buf != NULL) {
      UART2_TYPE->DR = (uint16_t)(buf[txIdx++] & 0x00FFu);
      if (txIdx >= txSize) {
        USART_ITConfig(UART2_TYPE, USART_IT_TXE, DISABLE);
        txBuffer = NULL;
        xSemaphoreGiveFromISR(txDoneSem, &xHigherPriorityTaskWoken);
      }
    } else {
      USART_ITConfig(UART2_TYPE, USART_IT_TXE, DISABLE);
    }
  }

  portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

LOG_GROUP_START(uart2)
LOG_ADD(LOG_UINT16, oreCnt, &uart2OreCnt)
LOG_ADD(LOG_UINT16, errCnt, &uart2ErrCnt)
LOG_ADD(LOG_UINT16, rxDrop, &uart2RxDrop)
LOG_ADD(LOG_UINT16, rxHiWtr, &uart2RxHiWtr)
LOG_GROUP_STOP(uart2)

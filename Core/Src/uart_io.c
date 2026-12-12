/**
  ******************************************************************************
  * @file    uart_io.c
  * @brief   非阻塞串口收发缓冲层
  *
  * 发送采用"环形缓冲 + HAL_UART_Transmit_IT 分段提交"：缓冲区里连续的一段
  * 交给 HAL 发送，发送完成回调里接着提交下一段。这样主循环永不阻塞，
  * 也不会出现两次 Transmit 重叠。
  ******************************************************************************
  */
#include "uart_io.h"
#include "tjc6_screen.h"
#include "usart.h"
#include "nav_io.h"
#include <string.h>

#define U1_RX_SIZE  512u
#define U1_TX_SIZE 2048u
#define PI_TX_SIZE   64u

/* 环形缓冲：head 由生产者写，tail 由消费者写，单生产者单消费者无需加锁 */
typedef struct {
  uint8_t *buf;
  uint16_t size;
  volatile uint16_t head;
  volatile uint16_t tail;
} Ring_t;

static uint8_t u1_rx_buf[U1_RX_SIZE];
static uint8_t u1_tx_buf[U1_TX_SIZE];
static uint8_t pi_tx_buf[PI_TX_SIZE];
static uint8_t pi_dma_buf[PI_DMA_SIZE];
static uint8_t u1_rx_byte;   /* HAL_UART_Receive_IT 的落地字节 */

static Ring_t u1_rx = { u1_rx_buf, U1_RX_SIZE, 0, 0 };
static Ring_t u1_tx = { u1_tx_buf, U1_TX_SIZE, 0, 0 };
static Ring_t pi_tx = { pi_tx_buf, PI_TX_SIZE, 0, 0 };

static volatile bool u1_tx_busy;
static volatile bool pi_tx_busy;
static UartIo_Stats_t stats;

/* ------------------------------ 环形缓冲操作 ------------------------------ */
static uint16_t ring_used(const Ring_t *r)
{
  return (uint16_t)((r->head + r->size - r->tail) % r->size);
}

/** 整条写入；空间不足返回 false 且不改变缓冲内容 */
static bool ring_push_all(Ring_t *r, const uint8_t *data, uint32_t len)
{
  if (len > (uint32_t)(r->size - 1u - ring_used(r))) return false;
  uint16_t head = r->head;
  for (uint32_t i = 0; i < len; i++) {
    r->buf[head] = data[i];
    head = (uint16_t)((head + 1u) % r->size);
  }
  r->head = head;
  return true;
}

/** 从 tail 起取一段物理连续的数据，返回长度（0 表示空） */
static uint16_t ring_contiguous(const Ring_t *r, const uint8_t **out)
{
  uint16_t head = r->head, tail = r->tail;
  if (head == tail) return 0;
  *out = &r->buf[tail];
  return (uint16_t)(head > tail ? head - tail : r->size - tail);
}

/* ------------------------------- 发送驱动 ------------------------------- */
/* 调用前后不假定中断状态；busy 标志保证同一时刻只有一次 Transmit 在进行 */
static void u1_tx_kick(void)
{
  if (u1_tx_busy) return;
  const uint8_t *chunk;
  uint16_t n = ring_contiguous(&u1_tx, &chunk);
  if (n == 0) return;
  u1_tx_busy = true;
  if (HAL_UART_Transmit_IT(&huart1, (uint8_t *)chunk, n) != HAL_OK) {
    u1_tx_busy = false;
  }
}

static void pi_tx_kick(void)
{
  if (pi_tx_busy) return;
  const uint8_t *chunk;
  uint16_t n = ring_contiguous(&pi_tx, &chunk);
  if (n == 0) return;
  pi_tx_busy = true;
  if (HAL_UART_Transmit_IT(&huart2, (uint8_t *)chunk, n) != HAL_OK) {
    pi_tx_busy = false;
  }
}

/* --------------------------------- 接口 --------------------------------- */
void UartIo_Init(void)
{
  u1_rx.head = u1_rx.tail = 0;
  u1_tx.head = u1_tx.tail = 0;
  pi_tx.head = pi_tx.tail = 0;
  u1_tx_busy = pi_tx_busy = false;
  memset(&stats, 0, sizeof stats);

  HAL_UART_Receive_IT(&huart1, &u1_rx_byte, 1);
  /* 循环模式：DMA 持续写入 pi_dma_buf，主循环按写指针取数，不依赖回调 */
  HAL_UART_Receive_DMA(&huart2, pi_dma_buf, PI_DMA_SIZE);
}

bool Uart1_ReadByte(uint8_t *out)
{
  if (u1_rx.head == u1_rx.tail) return false;
  *out = u1_rx.buf[u1_rx.tail];
  u1_rx.tail = (uint16_t)((u1_rx.tail + 1u) % u1_rx.size);
  return true;
}

bool Uart1_Write(const void *data, uint32_t len)
{
  if (!ring_push_all(&u1_tx, (const uint8_t *)data, len)) {
    stats.u1_tx_dropped++;
    return false;
  }
  u1_tx_kick();
  return true;
}

void Uart1_Puts(const char *s)
{
  (void)Uart1_Write(s, (uint32_t)strlen(s));
}

const uint8_t *Pi_DmaBuffer(void) { return pi_dma_buf; }

uint16_t Pi_DmaWritePos(void)
{
  /* 循环 DMA 的 NDTR 是剩余计数，写入位置 = 总长 - 剩余 */
  /* NDTR can read zero at reload. The consumer wraps modulo PI_DMA_SIZE
     and would never reach a producer position equal to PI_DMA_SIZE. */
  const uint32_t remaining = __HAL_DMA_GET_COUNTER(huart2.hdmarx);
  return (uint16_t)((PI_DMA_SIZE - remaining) % PI_DMA_SIZE);
}

bool Pi_Write(const void *data, uint32_t len)
{
  if (!ring_push_all(&pi_tx, (const uint8_t *)data, len)) {
    stats.pi_tx_dropped++;
    return false;
  }
  pi_tx_kick();
  return true;
}

const UartIo_Stats_t *UartIo_Stats(void) { return &stats; }

/* ------------------------------- HAL 回调 ------------------------------- */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance != USART1) return;   /* USART2 走循环 DMA，不用回调 */
  uint16_t next = (uint16_t)((u1_rx.head + 1u) % u1_rx.size);
  if (next != u1_rx.tail) {
    u1_rx.buf[u1_rx.head] = u1_rx_byte;
    u1_rx.head = next;
  } else {
    stats.u1_rx_dropped++;
  }
  HAL_UART_Receive_IT(&huart1, &u1_rx_byte, 1);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if(huart->Instance==USART6){Tjc6_TxComplete();return;}
  if (huart->Instance == USART1) {
    /* 本段已发完，推进 tail 后立即提交下一段 */
    u1_tx.tail = (uint16_t)((u1_tx.tail + huart->TxXferSize) % u1_tx.size);
    u1_tx_busy = false;
    u1_tx_kick();
  } else if (huart->Instance == USART2) {
    pi_tx.tail = (uint16_t)((pi_tx.tail + huart->TxXferSize) % pi_tx.size);
    pi_tx_busy = false;
    pi_tx_kick();
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if(huart->Instance==USART3){NavIo_UartError(huart);return;}
  if(huart->Instance==USART6){Tjc6_Error();return;}
  stats.uart_errors++;
  /* 溢出等错误不应让链路停摆：清状态后重新挂上接收 */
  if (huart->Instance == USART1) {
    HAL_UART_Receive_IT(&huart1, &u1_rx_byte, 1);
  } else if (huart->Instance == USART2) {
    if (huart->RxState != HAL_UART_STATE_BUSY_RX) {
      HAL_UART_Receive_DMA(&huart2, pi_dma_buf, PI_DMA_SIZE);
      stats.dma_restarts++;
    }
  }
}

/**
  ******************************************************************************
  * @file    uart_io.h
  * @brief   非阻塞串口收发缓冲层（HAL 中断发送 + 环形缓冲）
  *
  * USART1：接收走单字节中断，发送走中断（PC 串口助手 / slcan 命令）
  * USART2：接收走 DMA 循环缓冲，发送走中断（树莓派）
  *
  * 发送按"整条消息要么全进队列、要么不进"处理，避免对方收到半条消息。
  ******************************************************************************
  */
#ifndef __UART_IO_H__
#define __UART_IO_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/* 树莓派 DMA 接收缓冲区大小，必须是 2 的幂 */
#define PI_DMA_SIZE 512u

/** 初始化收发缓冲并启动 USART1 单字节接收、USART2 循环 DMA 接收 */
void UartIo_Init(void);

/* ----------------------------- USART1：PC 侧 ----------------------------- */
/** 取出一个已收到的字节，无数据返回 false */
bool Uart1_ReadByte(uint8_t *out);
/** 整条发送，队列空间不足时返回 false 且不写入任何字节 */
bool Uart1_Write(const void *data, uint32_t len);
/** 发送以 '\0' 结尾的字符串 */
void Uart1_Puts(const char *s);

/* --------------------------- USART2：树莓派侧 --------------------------- */
/** DMA 缓冲区首地址，供帧解析器直接读取 */
const uint8_t *Pi_DmaBuffer(void);
/** DMA 已写入的位置（0..PI_DMA_SIZE-1） */
uint16_t Pi_DmaWritePos(void);
/** 整条发送回帧 */
bool Pi_Write(const void *data, uint32_t len);

/* ------------------------------- 诊断计数 ------------------------------- */
typedef struct {
  uint32_t u1_rx_dropped;   /* USART1 接收缓冲满丢弃 */
  uint32_t u1_tx_dropped;   /* USART1 发送队列满丢弃 */
  uint32_t pi_tx_dropped;   /* USART2 发送队列满丢弃 */
  uint32_t uart_errors;     /* HAL 报告的串口错误次数 */
  uint32_t dma_restarts;    /* DMA 接收被重新启动次数 */
} UartIo_Stats_t;

const UartIo_Stats_t *UartIo_Stats(void);

#ifdef __cplusplus
}
#endif

#endif /* __UART_IO_H__ */

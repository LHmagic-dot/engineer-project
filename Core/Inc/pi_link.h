/**
  ******************************************************************************
  * @file    pi_link.h
  * @brief   树莓派 4B 二进制帧协议（USART2，PA2 发 / PA3 收，115200 8N1）
  *
  *   树莓派 -> STM32（18 字节）：A5 | 01 | Data[15] | 5A
  *   STM32 -> 树莓派（ 5 字节）：A5 | 02 | 'O' 'K'  | 5A
  *
  * 每收到一帧，回 OK 帧，并把内容转发到 USART1 的串口助手显示：
  *   [PI] <可见字符>  | A5 01 .. 5A
  ******************************************************************************
  */
#ifndef __PI_LINK_H__
#define __PI_LINK_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

#define FRAME_SOF            0xA5u
#define FRAME_EOF            0x5Au
#define FRAME_ID_PI_TO_STM32 0x01u
#define FRAME_ID_STM32_TO_PI 0x02u
#define FRAME_PI_LEN         18u
#define FRAME_DATA_LEN       15u

/** 收到一帧有效数据时的回调，data 为 15 字节载荷。可为 NULL。 */
typedef void (*PiLink_FrameCb_t)(const uint8_t *data);

void PiLink_Init(PiLink_FrameCb_t on_frame);

/** 在主循环里反复调用：取 DMA 新数据、组帧、回 OK、转发显示 */
void PiLink_Service(void);

typedef struct {
  uint32_t bytes;       /* 收到的总字节数 */
  uint32_t frames;      /* 有效帧数 */
  uint32_t bad;         /* 无效窗口数 */
  uint32_t bad_id;      /* 其中 ID 不对 */
  uint32_t bad_eof;     /* 其中帧尾不对 */
  uint32_t resync;      /* 滑动重同步次数 */
  uint32_t reply_drop;  /* 回帧因发送队列满而丢弃 */
  uint32_t mirrored;    /* 成功转发到串口助手的条数 */
} PiLink_Stats_t;

const PiLink_Stats_t *PiLink_Stats(void);

#ifdef __cplusplus
}
#endif

#endif /* __PI_LINK_H__ */

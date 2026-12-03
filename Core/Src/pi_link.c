/**
  ******************************************************************************
  * @file    pi_link.c
  * @brief   树莓派二进制帧收发
  *
  * 组帧用滑动窗口，不用空闲超时：
  *   1) 等到 SOF 才开始攒字节，攒满 18 字节为一个窗口；
  *   2) 窗口的 ID 和帧尾都对 -> 有效帧，回 OK；
  *   3) 窗口不对 -> 在窗口内找下一个 SOF，把剩余部分前移继续攒，
  *      丢一个字节最多损失一帧，不会持续错位；
  *   4) 载荷里出现的 0xA5 按普通数据处理，绝不中途重启。
  *
  * 曾经用过"半帧超过 5ms 无新字节就丢弃"的做法：树莓派按块发送，
  * 块间间隔常常超过 5ms，结果绝大多数帧被误判丢掉，表现为偶尔才收到一次。
  ******************************************************************************
  */
#include "pi_link.h"
#include "uart_io.h"
#include <string.h>

static uint8_t frame[FRAME_PI_LEN];
static uint8_t frame_idx;
static uint16_t scan_pos;              /* 下一个要检查的 DMA 字节位置 */
static uint32_t last_bad_shown_ms;     /* 坏帧显示限速 */
static PiLink_FrameCb_t frame_cb;
static PiLink_Stats_t stats;

static const char HEXCHARS[] = "0123456789ABCDEF";

/** 把本帧转发到串口助手：先可见文本，再完整 18 字节十六进制 */
static void mirror_frame(bool valid)
{
  char buf[128];
  unsigned n = 0;

  const char *pre = valid ? "[PI] " : "[PI!] ";
  while (*pre) buf[n++] = *pre++;

  unsigned shown = 0;
  for (unsigned i = 2; i < 2u + FRAME_DATA_LEN; i++) {
    char c = (char)frame[i];
    if (c == '\0') break;              /* 载荷用 0x00 补齐，到此为止 */
    buf[n++] = (c >= 0x20 && c <= 0x7E) ? c : '.';
    shown++;
  }
  if (shown == 0) { buf[n++] = '<'; buf[n++] = '>'; }

  buf[n++] = ' ';
  buf[n++] = ' ';
  buf[n++] = '|';
  buf[n++] = ' ';
  for (unsigned i = 0; i < FRAME_PI_LEN; i++) {
    buf[n++] = HEXCHARS[frame[i] >> 4];
    buf[n++] = HEXCHARS[frame[i] & 0x0Fu];
    if (i + 1u < FRAME_PI_LEN) buf[n++] = ' ';
  }
  buf[n++] = '\r';
  buf[n++] = '\n';

  if (Uart1_Write(buf, n)) stats.mirrored++;
}

static void frame_accepted(void)
{
  static const uint8_t reply[5] = {
    FRAME_SOF, FRAME_ID_STM32_TO_PI, 'O', 'K', FRAME_EOF
  };
  if (!Pi_Write(reply, sizeof reply)) stats.reply_drop++;
  mirror_frame(true);
  if (frame_cb) frame_cb(&frame[2]);
}

void PiLink_Init(PiLink_FrameCb_t on_frame)
{
  frame_cb = on_frame;
  frame_idx = 0;
  scan_pos = Pi_DmaWritePos();         /* 从当前位置开始，忽略上电前的残留 */
  last_bad_shown_ms = 0;
  memset(&stats, 0, sizeof stats);
}

void PiLink_Service(void)
{
  uint16_t pos = Pi_DmaWritePos();
  const uint8_t *dma = Pi_DmaBuffer();

  while (scan_pos != pos) {
    uint8_t b = dma[scan_pos];
    scan_pos = (uint16_t)((scan_pos + 1u) % PI_DMA_SIZE);
    stats.bytes++;

    if (frame_idx == 0 && b != FRAME_SOF) continue;   /* 等帧头 */
    frame[frame_idx++] = b;
    if (frame_idx < FRAME_PI_LEN) continue;

    bool ok = (frame[1] == FRAME_ID_PI_TO_STM32) &&
              (frame[FRAME_PI_LEN - 1] == FRAME_EOF);
    if (ok) {
      stats.frames++;
      frame_accepted();
      frame_idx = 0;
      continue;
    }

    stats.bad++;
    if (frame[1] != FRAME_ID_PI_TO_STM32) stats.bad_id++;
    if (frame[FRAME_PI_LEN - 1] != FRAME_EOF) stats.bad_eof++;
    if ((HAL_GetTick() - last_bad_shown_ms) > 1000u) {   /* 坏帧最多每秒显示一次 */
      last_bad_shown_ms = HAL_GetTick();
      mirror_frame(false);
    }

    /* 在窗口内找下一个帧头，保留其后的字节继续组帧 */
    unsigned k = 1;
    while (k < FRAME_PI_LEN && frame[k] != FRAME_SOF) k++;
    if (k < FRAME_PI_LEN) {
      memmove(frame, frame + k, FRAME_PI_LEN - k);
      frame_idx = (uint8_t)(FRAME_PI_LEN - k);
      stats.resync++;
    } else {
      frame_idx = 0;
    }
  }
}

const PiLink_Stats_t *PiLink_Stats(void) { return &stats; }

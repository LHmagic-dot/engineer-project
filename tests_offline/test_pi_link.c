/**
  ******************************************************************************
  * @file    test_pi_link.c
  * @brief   在电脑上直接编译运行 Core/Src/pi_link.c，验证帧解析逻辑
  *
  * 用桩函数替代 HAL 和 uart_io：DMA 缓冲区由测试代码写入，
  * 回帧和转发内容被记录下来再核对。
  *
  * 运行：tools/run_host_test.sh
  ******************************************************************************
  */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ---- 桩：替代 main.h / HAL ---- */
static uint32_t fake_tick;
uint32_t HAL_GetTick(void) { return fake_tick; }

/* ---- 桩：替代 uart_io ---- */
#define PI_DMA_SIZE 512u
static uint8_t dma_buf[PI_DMA_SIZE];
static uint16_t dma_wpos;
static unsigned replies, mirrors, bad_mirrors;
static char last_mirror[160];

const uint8_t *Pi_DmaBuffer(void) { return dma_buf; }
uint16_t Pi_DmaWritePos(void) { return dma_wpos; }

bool Pi_Write(const void *data, uint32_t len)
{
  static const uint8_t ok[5] = { 0xA5, 0x02, 'O', 'K', 0x5A };
  if (len != 5 || memcmp(data, ok, 5) != 0) {
    printf("FAIL: 回帧内容不对\n");
    exit(1);
  }
  replies++;
  return true;
}

bool Uart1_Write(const void *data, uint32_t len)
{
  if (len >= sizeof last_mirror) len = sizeof last_mirror - 1;
  memcpy(last_mirror, data, len);
  last_mirror[len] = '\0';
  if (strncmp(last_mirror, "[PI!]", 5) == 0) bad_mirrors++;
  else mirrors++;
  return true;
}

/* 让 pi_link.c 看到桩而不是真实头文件 */
#define __MAIN_H
#define __UART_IO_H__
#include "../Core/Inc/pi_link.h"
#include "../Core/Src/pi_link.c"

/* ---- 测试工具 ---- */
static unsigned frames_seen;
static void on_frame(const uint8_t *data) { (void)data; frames_seen++; }

/** 模拟 DMA 写入：按 chunk 大小分块推进写指针，每块之后跑一次解析 */
static void feed(const uint8_t *bytes, size_t n, size_t chunk)
{
  size_t i = 0;
  while (i < n) {
    size_t k = chunk ? chunk : (size_t)(1 + rand() % 40);
    for (size_t j = 0; j < k && i < n; j++, i++) {
      dma_buf[dma_wpos] = bytes[i];
      dma_wpos = (uint16_t)((dma_wpos + 1u) % PI_DMA_SIZE);
    }
    fake_tick += 7;          /* 块间隔 7ms，超过旧方案的 5ms 超时 */
    PiLink_Service();
  }
}

static size_t make_frame(uint8_t *out, const uint8_t *payload, size_t plen)
{
  out[0] = 0xA5;
  out[1] = 0x01;
  memset(out + 2, 0, 15);
  memcpy(out + 2, payload, plen);
  out[17] = 0x5A;
  return 18;
}

static void reset(void)
{
  dma_wpos = 0;
  replies = mirrors = bad_mirrors = frames_seen = 0;
  fake_tick = 0;
  PiLink_Init(on_frame);
}

static int failures;
static void check(const char *name, unsigned got, unsigned want)
{
  bool ok = (got == want);
  printf("  %-38s %s (%u/%u)\n", name, ok ? "通过" : "失败", got, want);
  if (!ok) failures++;
}

int main(void)
{
  enum { N = 200 };
  static uint8_t stream[N * 18 + 64];
  srand(1);

  /* 构造 200 帧，其中两帧载荷含 0xA5 */
  size_t len = 0;
  for (int i = 0; i < N; i++) {
    char msg[16];
    int ml = snprintf(msg, sizeof msg, "MSG%d", i);
    if (i == 50) {
      const uint8_t p[] = { 'A', 0xA5, 'B' };
      len += make_frame(stream + len, p, sizeof p);
    } else if (i == 120) {
      uint8_t p[15];
      memset(p, 0xA5, sizeof p);
      len += make_frame(stream + len, p, sizeof p);
    } else {
      len += make_frame(stream + len, (const uint8_t *)msg, (size_t)ml);
    }
  }

  printf("树莓派帧解析（pi_link.c 原样编译）\n");

  reset(); feed(stream, len, 1);
  check("逐字节到达", frames_seen, N);
  check("  回 OK 帧数", replies, N);

  reset(); feed(stream, len, 0);
  check("随机分块到达（块间 7ms）", frames_seen, N);

  /* 块大小必须小于 DMA 缓冲区（512），否则未读数据被覆盖，那是溢出而非解析问题。
   * 360 字节一块，3600 字节总量会跨越 DMA 回绕点 7 次。 */
  reset(); feed(stream, len, 18 * 20);
  check("整块到达（跨越 DMA 回绕）", frames_seen, N);

  /* 中间丢一个字节：最多损失 1 帧，之后马上恢复 */
  reset();
  {
    static uint8_t lossy[sizeof stream];
    size_t drop_at = 18 * 10 + 7;
    memcpy(lossy, stream, drop_at);
    memcpy(lossy + drop_at, stream + drop_at + 1, len - drop_at - 1);
    feed(lossy, len - 1, 0);
  }
  check("丢 1 字节后损失不超过 1 帧", frames_seen >= N - 1 ? 1u : 0u, 1u);

  /* 帧前有垃圾字节 */
  reset();
  {
    const uint8_t junk[] = { 0x00, 0xFF, 0x5A, 0x01, 0x33 };
    feed(junk, sizeof junk, 0);
    feed(stream, len, 0);
  }
  check("帧前有垃圾字节", frames_seen, N);

  /* 显示格式 */
  reset();
  {
    uint8_t f[18];
    make_frame(f, (const uint8_t *)"hello", 5);
    feed(f, 18, 18);
  }
  const char *want = "[PI] hello  | A5 01 68 65 6C 6C 6F 00 00 00 00 00 00 00 00 00 00 5A\r\n";
  check("串口助手显示格式", strcmp(last_mirror, want) == 0 ? 1u : 0u, 1u);

  printf(failures ? "\n有 %d 项失败\n" : "\n全部通过\n", failures);
  return failures ? 1 : 0;
}

/**
  ******************************************************************************
  * @file    slcan.c
  * @brief   USART1 上的 slcan ASCII 协议实现
  ******************************************************************************
  */
#include "slcan.h"
#include "app.h"
#include "nav_io.h"
#include "ops_port.h"
#if RC_ENCODER_MANUAL
#define DRIVE_QUERY 'E'
#define DRIVE_LINK "LENC1G\r"
#define DRIVE_DENIED "W,ENC\r"
#define DRIVE_LOCK "W,ENC_LOCK\r"
#else
#define DRIVE_QUERY '2'
#define DRIVE_LINK "LOPS2G\r"
#define DRIVE_DENIED "W,OPS\r"
#define DRIVE_LOCK "W,OPS_LOCK\r"
#endif
#include "can.h"
#include "can_bridge.h"
#include "pi_link.h"
#include "uart_io.h"
#include "mechanism_app.h"
#include "board_CAN2_1M_X35_ID5_X28_ID6_DM4310_MANUAL_JOG.h"
#include <stdbool.h>
#include <string.h>

#define LINE_MAX 40u

static char line[LINE_MAX];
static unsigned line_len;
static bool line_overflow;
static bool wheel_timeout_reported;

static const char HEXCHARS[] = "0123456789ABCDEF";

static int hexval(char c)
{
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

static bool parse_hex(const char *s, unsigned n, uint32_t *out)
{
  uint32_t v = 0;
  for (unsigned i = 0; i < n; i++) {
    int h = hexval(s[i]);
    if (h < 0) return false;
    v = (v << 4) | (uint32_t)h;
  }
  *out = v;
  return true;
}

static char *put_hex(char *p, uint32_t v, unsigned digits)
{
  while (digits--) *p++ = HEXCHARS[(v >> (4u * digits)) & 0xFu];
  return p;
}

static void reply_bell(void) { Uart1_Puts("\a"); }

/** 把收到的 CAN 帧按 slcan 格式上报 */
static bool report_frame(const CanFrame_t *f)
{
  char buf[32];
  char *p = buf;
  *p++ = f->ext ? (f->rtr ? 'R' : 'T') : (f->rtr ? 'r' : 't');
  p = put_hex(p, f->id, f->ext ? 8u : 3u);
  *p++ = (char)('0' + f->dlc);
  if (!f->rtr) {
    for (unsigned i = 0; i < f->dlc; i++) p = put_hex(p, f->data[i], 2);
  }
  *p++ = '\r';
  return Uart1_Write(buf, (uint32_t)(p - buf));
}

static void handle_frame_cmd(const char *s, unsigned n)
{
  bool ext = (s[0] == 'T' || s[0] == 'R');
  bool rtr = (s[0] == 'R' || s[0] == 'r');
  unsigned idlen = ext ? 8u : 3u;

  if (!CanBridge_IsOpen() || n < idlen + 2u) { reply_bell(); return; }

  uint32_t id, dlc;
  if (!parse_hex(s + 1, idlen, &id) ||
      !parse_hex(s + 1 + idlen, 1, &dlc) || dlc > 8u ||
      (ext ? id > 0x1FFFFFFFu : id > 0x7FFu)) { reply_bell(); return; }

  CanFrame_t f = { .id = id, .ext = ext, .rtr = rtr, .dlc = (uint8_t)dlc };
  if (!rtr) {
    if (n != idlen + 2u + 2u * dlc) { reply_bell(); return; }
    for (unsigned i = 0; i < dlc; i++) {
      uint32_t b;
      if (!parse_hex(s + idlen + 2u + 2u * i, 2, &b)) { reply_bell(); return; }
      f.data[i] = (uint8_t)b;
    }
  }

  if (CanBridge_WheelTimeoutMask() && f.ext && !f.rtr && f.dlc == 7u &&
      f.data[0] == 0xf6u && (f.data[2] || f.data[3])) {
    Uart1_Puts("W,TIMEOUT\r");
    reply_bell();
    return;
  }
  /* Report a refused start as well as an in-motion trip. Never silently
   * accept a vector when the sensor or its telemetry session is missing. */
  if (f.ext && !f.rtr && f.dlc == 7u && f.data[0] == 0xf6u &&
      (f.data[2] || f.data[3]) && !OpsPort_DriveReady(HAL_GetTick())) {
    Uart1_Puts(DRIVE_DENIED); reply_bell(); return;
  }
  if (!Mechanism_AllowRaw(&f) || !CanBridge_Send(&f)) { reply_bell(); return; }
  Uart1_Puts(ext ? "Z\r" : "z\r");
}

/** 扩展诊断：一行键值对，便于 PC 端直接解析 */
static void handle_diag(void)
{
  const CanBridge_Stats_t *c = CanBridge_Stats();
  const PiLink_Stats_t *p = PiLink_Stats();
  const UartIo_Stats_t *u = UartIo_Stats();

  const struct { const char *name; uint32_t v; } items[] = {
    { "E,ESR=",       hcan1.Instance->ESR },
    { ",MSR=",        hcan1.Instance->MSR },
    { ",TXOK=",       c->tx_ok },
    { ",TXFAIL=",     c->tx_fail },
    { ",TXABORT=",    c->tx_abort },
    { ",TXQFULL=",    c->tx_queue_full },
    { ",RXOVF=",      c->rx_dropped },
    { ",WEXP=",      CanBridge_WheelTimeoutMask() },
    { ",FAILSAFE=",   c->failsafe_count },
    { ",PI_FRAMES=",  p->frames },
    { ",PI_BAD=",     p->bad },
    { ",PI_BADID=",   p->bad_id },
    { ",PI_BADEOF=",  p->bad_eof },
    { ",PI_BYTES=",   p->bytes },
    { ",PI_RESYNC=",  p->resync },
    { ",PI_TXQ=",     p->reply_drop },
    { ",PI_MIRROR=",  p->mirrored },
    { ",UOVF=",       u->u1_rx_dropped + u->u1_tx_dropped + u->pi_tx_dropped },
    { ",UERR=",       u->uart_errors },
    { ",DMARST=",     u->dma_restarts },
    { ",FLAGS=",      (uint32_t)(1u | (CanBridge_IsOpen() ? 2u : 0u)) },
  };

  char buf[400];
  char *q = buf;
  for (unsigned i = 0; i < sizeof items / sizeof items[0]; i++) {
    size_t l = strlen(items[i].name);
    if ((size_t)(q - buf) + l + 9u > sizeof buf) { reply_bell(); return; }
    memcpy(q, items[i].name, l);
    q = put_hex(q + l, items[i].v, 8);
  }
  *q++ = '\r';
  (void)Uart1_Write(buf, (uint32_t)(q - buf));
}

static void handle_line(const char *s, unsigned n)
{
  if (n == 0) return;    /* 保活，不回复 */
  if (Mechanism_Command(s,n)) return;

  switch (s[0]) {
  case 'P': {
    uint32_t token;
    if (n == 2u && s[1] == '?') OpsPort_Print();
#if RC_EN1_OPS
    else if (n == 6u && s[1] == '2' && parse_hex(s+2,4,&token)) Observer_Reply((uint16_t)token);
#endif
    else if (n == 6u && s[1] == DRIVE_QUERY && parse_hex(s+2,4,&token)) OpsPort_Reply((uint16_t)token);
    else reply_bell();
    break;
  }
  case 'Q':
    if (n == 2u && s[1] == '?') App_ReportTask(); else reply_bell();
    break;
  case 'S':
    if (n == 2 && s[1] == '6') Uart1_Puts("\r"); else reply_bell();
    break;
  case 'O':
    if (n == 1u && CanBridge_Open()) Uart1_Puts("\r"); else reply_bell();
    break;
  case 'C':
    if (n != 1u) { reply_bell(); break; }
    Mechanism_Stop();
    CanBridge_Close();
    Uart1_Puts("\r");
    break;
  case 'V': Uart1_Puts("V1013\r"); break;
  case 'N': Uart1_Puts("NX42S\r"); break;
  case 'F': {
    uint32_t esr = hcan1.Instance->ESR;
    uint8_t fl = CanBridge_TakeStatusLatch();
    if (esr & CAN_ESR_EWGF) fl |= 0x04u;
    if (esr & CAN_ESR_EPVF) fl |= 0x20u;
    if (CanBridge_Stats()->rx_dropped) fl |= 0x08u;
    char buf[4] = { 'F', HEXCHARS[fl >> 4], HEXCHARS[fl & 0xFu], '\r' };
    (void)Uart1_Write(buf, 4);
    break;
  }
  case 'E': handle_diag(); break;
  case 'L':
#if RC_EN1_OPS
    if(n==2u && s[1]=='3'){Uart1_Puts("LENC1OPS50\r");break;}
    if(n==2u && s[1]=='G'){Uart1_Puts(EncoderPort_BindOps()?"LG,OK\r":"LG,NO\r");break;}
#endif
    if(!RC_LEGACY_IMU_ENABLED){Uart1_Puts(DRIVE_LINK);break;}
    if (n == 1u) NavIo_PrintDiagnostics();
    else if (n == 2u && s[1] == '?') Uart1_Puts("LNAV1\r");
    else if (n == 2u && s[1] == '2') NavIo_PrintSensors();
    else if (n == 2u && s[1] == '1') NavIo_PrintRaw();
    else if (n == 2u && s[1] == '0') { NavIo_ResetOrigin(); Uart1_Puts("L RESET\r"); }
    else reply_bell();
    break;
  case 'T': case 't': case 'R': case 'r': handle_frame_cmd(s, n); break;
  default: reply_bell(); break;
  }
}

void Slcan_Init(void)
{
  line_len = 0;
  line_overflow = false;
  wheel_timeout_reported = false;
}

void Slcan_Service(void)
{
  uint8_t c;
  while (Uart1_ReadByte(&c)) {
    CanBridge_NoteHostActivity();
    if (c == '\r' || c == '\n') {
      if (line_overflow) reply_bell();
      else handle_line(line, line_len);
      line_len = 0;
      line_overflow = false;
    } else if (line_len < LINE_MAX) {
      line[line_len++] = (char)c;
    } else {
      line_overflow = true;
    }
  }

  /* Report asynchronously even if the PC is now only polling. Retry on
   * backpressure. A rejected restart also reports the latched condition. */
  if (!CanBridge_WheelTimeoutMask()) wheel_timeout_reported = false;
  else if (!wheel_timeout_reported)
    wheel_timeout_reported = CanBridge_OpsTrip()
        ? Uart1_Write(DRIVE_LOCK, sizeof(DRIVE_LOCK) - 1u)
        : Uart1_Write("W,TIMEOUT\r", sizeof("W,TIMEOUT\r") - 1u);

  /* 把收到的 CAN 帧上报给 PC；发送队列满时留到下一轮，不丢帧 */
  CanFrame_t f;
  while (CanBridge_Peek(&f)) {
    if (!report_frame(&f)) break;   /* 队列满：保留该帧，下一轮再报 */
    if (f.ext && !f.rtr && f.dlc==7 && !(f.id&255u) && f.id<=0x400u && f.data[0]==0x36)
      OpsPort_Position(f.id>>8,f.data,f.received_ms);
#if RC_ENCODER_MANUAL
    if (f.ext && !f.rtr && !(f.id&255u) && f.id<=0x400u && f.dlc<=8)
      EncoderPort_Observe(f.id>>8,f.data,f.dlc,f.received_ms);
#endif
    Mechanism_OnCan(&f);
    CanBridge_Pop();
  }
}

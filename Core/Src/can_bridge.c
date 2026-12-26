/**
  ******************************************************************************
  * @file    can_bridge.c
  * @brief   CAN1 收发与掉线保护
  ******************************************************************************
  */
#include "can_bridge.h"
#include "can.h"
#include "nav_io.h"
#include "ops_port.h"
#include <string.h>

#define HOST_TIMEOUT_MS       500u
#define TX_MAILBOX_TIMEOUT_MS  20u
#define CTX_N 32u
#define CRX_N 64u

/* 张大头 Emm 固件命令码 */
#define ZDT_CMD_SPEED   0xF6u
#define ZDT_CMD_POS     0xFDu
#define ZDT_CMD_STOP    0xFEu
#define ZDT_CMD_ENABLE  0xF3u
#define ZDT_CHECK       0x6Bu

static CanFrame_t ctx_q[CTX_N];
static bool ctx_observer[CTX_N];
static uint16_t ctx_head, ctx_tail;
static volatile CanFrame_t crx_q[CRX_N];
static volatile uint16_t crx_head, crx_tail;

static bool mb_busy[3];
static uint32_t mb_start[3];
static uint32_t mb_mailbox[3];

static bool can_open;
static uint32_t last_host_ms;
static uint32_t motion_mask[8];     /* 每个 bit 对应一个电机地址 0..255 */
static uint8_t status_latch;
/* Addresses 1..4 use Emm F6, refreshed by the PC every 100 ms. Activity
 * on the UART or another wheel is never a renewal. Main-loop ownership. */
#define WHEEL_TIMEOUT_MS 500u
static uint32_t wheel_at[4], queued_at[CTX_N];
static uint8_t wheel_expired, wheel_submitted;
static bool ops_trip;
bool CanBridge_OpsTrip(void) { return ops_trip; }
static uint32_t submitted_at[4];

/* A submitted nonzero F6 may be followed by exactly one braking interval.
 * Keep it separate from the command watchdog and from standstill proof. */
typedef struct {
  uint32_t start, sample;
  uint16_t peak, last;
  bool running, braking, falling, reverse, zero, settled, pulse;
} WheelBrake;
static WheelBrake brakes[4];

static bool brake_expired(const WheelBrake *b,uint32_t now)
{
  uint32_t age=now-b->start;
  uint32_t gap=now-b->sample;
  uint32_t limit=450u+14u*b->peak;
  /* Only the single-sample check after two zeros gets a minimum window.
   * Keep measuring from the first zero command, including across FE. */
  if (b->settled && limit<900u) limit=900u;
  return age>=2100u || age>=limit || gap>=(b->pulse?150u:300u);
}

void CanBridge_ObserveWheelSpeed(unsigned address,uint16_t rpm,bool reverse,uint32_t received_ms)
{
  if (address<1 || address>4) return;
  WheelBrake *b=&brakes[address-1];
  OpsPort_Wheel(address,rpm,received_ms);
  if (!b->braking || (uint32_t)(received_ms-b->sample)>=0x80000000u) return;
  uint32_t age=received_ms-b->start;
  if (brake_expired(b,received_ms) || rpm>140u) { b->braking=false; return; }
  b->sample=received_ms;
  /* Only linked operation can consume this single 1 RPM sample.
   * The very next sample ends the exception. Standstill still requires zero. */
  if (b->settled) {
    if (b->pulse || rpm>1u) b->braking=false;
    else b->pulse=rpm==1u;
    return;
  }
  /* Even a short tap may already have reached zero at the first poll. */
  if (!rpm && b->zero) {
    b->settled=true;
    b->falling=false;
    return;
  }
  /* Capture actual speed at release, allowing one 10 Hz poll of drive lag.
   * Afterwards require a falling envelope (50 RPM/s), not monotone samples:
   * the measured 0x35 reports ripple and occasionally cross zero. */
  if (age<=180u) {
    if (rpm>b->peak) { b->peak=rpm; b->reverse=reverse; }
  } else {
    uint32_t drop=(age-180u)/20u;
    if (!b->peak || (rpm>5u && (reverse!=b->reverse || rpm+drop>b->peak)) ||
        rpm>b->last+12u) {
      b->braking=false;
      return;
    }
    b->falling=rpm+4u<=b->peak;
  }
  b->zero=!rpm;
  b->last=rpm;
}

uint8_t CanBridge_BrakingWheelMask(uint32_t now)
{
  uint8_t mask=0;
  for (unsigned i=0;i<4;i++) {
    WheelBrake *b=&brakes[i];
    if (b->braking && brake_expired(b,now)) b->braking=false;
    if (b->braking && (b->falling||b->pulse)) mask|=(uint8_t)(1u<<(i+1));
  }
  return mask;
}

uint8_t CanBridge_RecentWheelMask(uint32_t now)
{
  for (unsigned a=1; a<=4; ++a)
    if ((uint32_t)(now-submitted_at[a-1]) >= WHEEL_TIMEOUT_MS)
      wheel_submitted &= (uint8_t)~(1u << a);
  return wheel_submitted;
}
static bool is_wheel_frame(const CanFrame_t *f)
{
  return f->ext && !f->rtr && !(f->id & 255u) && f->id >= 0x100u && f->id <= 0x400u;
}

static uint8_t moving_wheel(const CanFrame_t *f)
{
  if (!is_wheel_frame(f) ||
      f->dlc != 7u || f->data[0] != ZDT_CMD_SPEED || f->data[1] > 1u ||
      f->data[5] || f->data[6] != ZDT_CHECK || !(f->data[2] || f->data[3])) return 0;
  return (uint8_t)(f->id >> 8);
}
static CanBridge_Stats_t stats;

/* ------------------------------ 运动状态跟踪 ------------------------------ */
static bool motion_any(void)
{
  for (unsigned i = 0; i < 8; i++) if (motion_mask[i]) return true;
  return false;
}

/** 根据发出的帧更新"哪些电机正在动"，供掉线保护使用 */
static void motion_track(const CanFrame_t *f)
{
  if (!f->ext || f->rtr || f->dlc == 0) return;
  if ((f->id & 0xFFu) != 0u || f->id > 0xFFFFu) return;   /* 只认 (addr<<8) */

  uint8_t addr = (uint8_t)(f->id >> 8);
  uint32_t bit = 1u << (addr & 31u);

  switch (f->data[0]) {
  case ZDT_CMD_SPEED: {
    /* Emm 速度帧 7 字节（速度在 byte2..3）；X 固件 8 字节（在 byte4..5） */
    bool zero = (f->dlc == 7u) ? (f->data[2] == 0 && f->data[3] == 0)
                               : (f->data[4] == 0 && f->data[5] == 0);
    if (zero) motion_mask[addr >> 5] &= ~bit;
    else      motion_mask[addr >> 5] |= bit;
    break;
  }
  case ZDT_CMD_POS:
    motion_mask[addr >> 5] |= bit;
    break;
  case ZDT_CMD_STOP:
    if (addr == 0) memset(motion_mask, 0, sizeof motion_mask);
    else motion_mask[addr >> 5] &= ~bit;
    break;
  case ZDT_CMD_ENABLE:
    if (f->dlc >= 3u && f->data[2] == 0u) {   /* 失能 */
      if (addr == 0) memset(motion_mask, 0, sizeof motion_mask);
      else motion_mask[addr >> 5] &= ~bit;
    }
    break;
  default:
    break;
  }
}

static bool ctx_push(const CanFrame_t *f)
{
  uint16_t next = (uint16_t)((ctx_head + 1u) % CTX_N);
  if (next == ctx_tail) { stats.tx_queue_full++; return false; }
  queued_at[ctx_head] = HAL_GetTick();
  ctx_q[ctx_head] = *f;
  ctx_observer[ctx_head] = false;
  ctx_head = next;
  return true;
}

/** 给所有正在动的电机补发停止帧；先清队列，避免旧速度指令盖过停止 */
static void failsafe_stop_all(void)
{
  if (!can_open || !motion_any()) return;

  HAL_CAN_AbortTxRequest(&hcan1, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
  ctx_head = ctx_tail = 0;
  memset(mb_busy, 0, sizeof mb_busy);

  for (unsigned addr = 0; addr < 256u; addr++) {
    uint32_t bit = 1u << (addr & 31u);
    if (!(motion_mask[addr >> 5] & bit)) continue;
    CanFrame_t f = {
      .id = (uint32_t)addr << 8, .ext = 1, .rtr = 0, .dlc = 4,
      .data = { ZDT_CMD_STOP, 0x98, 0x00, ZDT_CHECK }
    };
    if (!ctx_push(&f)) break;      /* 队列满，剩下的下一轮再补 */
    motion_mask[addr >> 5] &= ~bit;
  }
  stats.failsafe_count++;
}

/* A missed deadline invalidates the whole chassis vector. Keep the fault
 * latched until a real close/open, so a delayed PC refresh cannot restart it.
 * The mask uses address bits, including bit 4 for wheel 4. */
uint8_t CanBridge_WheelTimeoutMask(void) { return wheel_expired; }

static void check_wheel_deadlines(void)
{
  uint32_t now = HAL_GetTick();
  (void)CanBridge_RecentWheelMask(now);
  (void)CanBridge_BrakingWheelMask(now);
  uint8_t late = 0;
  /* Also check queued requests. An OPS outage invalidates the entire drive
   * vector, even when PC keepalives and new speed commands keep arriving. */
  uint8_t active = (uint8_t)(motion_mask[0] & 0x1eu);
  if (active && !OpsPort_DriveReady(now)) {
    ops_trip = true;
    late |= active;
  }
  for (unsigned a = 1; a <= 4; ++a)
    if ((motion_mask[0] & (1u << a)) && (uint32_t)(now - wheel_at[a-1]) >= WHEEL_TIMEOUT_MS)
      late |= (uint8_t)(1u << a);
  if (ctx_head != ctx_tail && (uint32_t)(now - queued_at[ctx_tail]) >= WHEEL_TIMEOUT_MS) {
    uint8_t a = moving_wheel(&ctx_q[ctx_tail]);
    if (a) late |= (uint8_t)(1u << a);
  }
  if (late) {
    wheel_expired |= late;
    failsafe_stop_all();
  }
}

/* Do not retire a moving wheel just because a zero has been queued behind
 * it. After submitting a stop, preserve any later queued restart. */
static void track_submission(const CanFrame_t *f)
{
  if (!is_wheel_frame(f)) return;
  if (f->data[0] != ZDT_CMD_STOP && f->data[0] != ZDT_CMD_ENABLE &&
      f->data[0] != ZDT_CMD_SPEED) return;
  uint8_t a = moving_wheel(f);
  if (a) {
    brakes[a-1]=(WheelBrake){.running=true};
    submitted_at[a-1] = HAL_GetTick();
    wheel_submitted |= (uint8_t)(1u << a);
    return;
  }
  unsigned address=f->id>>8;
  WheelBrake *b=&brakes[address-1];
  if (f->data[0]!=ZDT_CMD_SPEED) {
    /* Normal coast completion sends FE after confirmed zero. It cannot
     * initiate a window, extend it or preserve ongoing deceleration. */
    if (f->data[0]!=ZDT_CMD_STOP || !b->settled) *b=(WheelBrake){0};
  }
  else if (b->running) {
    uint32_t now=HAL_GetTick();
    bool allow=!wheel_expired && (CanBridge_RecentWheelMask(now)&(1u<<address));
    *b=(WheelBrake){.braking=allow,.start=now,.sample=now};
  }
  for (unsigned i = (ctx_tail + 1u) % CTX_N; i != ctx_head; i = (i + 1u) % CTX_N)
    if (ctx_q[i].id == f->id && moving_wheel(&ctx_q[i])) return;
  motion_track(f);
}

/* --------------------------------- 接口 --------------------------------- */
void CanBridge_Init(void)
{
  ctx_head = ctx_tail = 0;
  crx_head = crx_tail = 0;
  memset(mb_busy, 0, sizeof mb_busy);
  memset(motion_mask, 0, sizeof motion_mask);
  memset(&stats, 0, sizeof stats);
  can_open = false;
  ops_trip = false;
  status_latch = 0;
  wheel_expired = wheel_submitted = 0;
  memset(brakes,0,sizeof brakes);
  last_host_ms = HAL_GetTick();
}

bool CanBridge_Open(void)
{
  if (can_open) return true;

  /* 滤波器 bank0：32 位掩码模式、掩码全 0 -> 全部收进 FIFO0 */
  CAN_FilterTypeDef filt = {0};
  filt.FilterBank = 0;
  filt.FilterMode = CAN_FILTERMODE_IDMASK;
  filt.FilterScale = CAN_FILTERSCALE_32BIT;
  filt.FilterIdHigh = 0x0000;
  filt.FilterIdLow = 0x0000;
  filt.FilterMaskIdHigh = 0x0000;
  filt.FilterMaskIdLow = 0x0000;
  filt.FilterFIFOAssignment = CAN_FILTER_FIFO0;
  filt.FilterActivation = CAN_FILTER_ENABLE;
  filt.SlaveStartFilterBank = 14;
  if (HAL_CAN_ConfigFilter(&hcan1, &filt) != HAL_OK) return false;

  if (HAL_CAN_Start(&hcan1) != HAL_OK) return false;
  /* TX_MAILBOX_EMPTY 让发送完成/放弃回调生效，诊断里的 TXOK/TXFAIL 才有数 */
  if (HAL_CAN_ActivateNotification(&hcan1,
        CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO0_OVERRUN |
        CAN_IT_TX_MAILBOX_EMPTY) != HAL_OK) {
    HAL_CAN_Stop(&hcan1);
    return false;
  }

  ctx_head = ctx_tail = 0;
  crx_head = crx_tail = 0;
  memset(mb_busy, 0, sizeof mb_busy);
  wheel_expired = wheel_submitted = 0;
  memset(brakes,0,sizeof brakes);
  OpsPort_NewSession();
  ops_trip = false;
  can_open = true;
  return true;
}

void CanBridge_Close(void)
{
  if (!can_open) return;

  failsafe_stop_all();
  /* 给停止帧留出发完的时间，再停外设 */
  uint32_t t0 = HAL_GetTick();
  while (ctx_tail != ctx_head && (HAL_GetTick() - t0) < 50u) CanBridge_Service();
  t0 = HAL_GetTick();
  while ((HAL_GetTick() - t0) < 5u) CanBridge_Service();

  HAL_CAN_DeactivateNotification(&hcan1,
      CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO0_OVERRUN | CAN_IT_TX_MAILBOX_EMPTY);
  HAL_CAN_AbortTxRequest(&hcan1, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
  HAL_CAN_Stop(&hcan1);

  ctx_head = ctx_tail = 0;
  memset(mb_busy, 0, sizeof mb_busy);
  can_open = false;
}

bool CanBridge_IsOpen(void) { return can_open; }

static bool set_wheel_pid_preset(uint8_t preset, bool save)
{
  /* Reserve the entire 12-frame transaction before enqueueing any fragment.
   * No ISR writes ctx_q. Flash save is confined to validated preset 5. */
  if (!can_open || preset > 5u || (save && preset != 5u) || motion_any() ||
      ctx_head != ctx_tail || HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) != 3u) return false;
  for (unsigned i=0;i<3u;i++) if (mb_busy[i]) return false;
  static const uint32_t parameters[6][3]={
    {18000u,20u,1024000u},{18000u,10u,1024000u},{18000u,20u,768000u},
    {18000u,20u,1280000u},{13500u,20u,1024000u},{22500u,20u,1024000u}
  };
  uint8_t payload[15]={0xc3u,save?1u:0u};
  for(unsigned parameter=0;parameter<3u;parameter++)
    for(unsigned byte=0;byte<4u;byte++)
      payload[2u+parameter*4u+byte]=(uint8_t)(parameters[preset][parameter]>>(24u-byte*8u));
  payload[14]=0x6bu;
  for (unsigned address=1;address<=4u;address++) {
    for (unsigned packet=0;packet<3u;packet++) {
      CanFrame_t f={.id=(address<<8)|packet,.ext=1u,.dlc=1u,.data={0x4au}};
      for(unsigned j=packet*7u;j<sizeof payload && j<(packet+1u)*7u;j++)
        f.data[f.dlc++]=payload[j];
      (void)ctx_push(&f); /* Empty 31-slot queue has room for all 12 fragments. */
    }
  }
  return true;
}

bool CanBridge_SetWheelPidPreset(uint8_t preset)
{
  return set_wheel_pid_preset(preset,false);
}

bool CanBridge_SaveWheelPidPreset5(void)
{
  return set_wheel_pid_preset(5u,true);
}

bool CanBridge_SetWheelKi(uint8_t ki)
{
  if(ki!=10u&&ki!=20u)return false;
  return CanBridge_SetWheelPidPreset(ki==10u?1u:0u);
}

bool CanBridge_Send(const CanFrame_t *f)
{
  if (!can_open) return false;
  check_wheel_deadlines();
  /* Only the deployed Emm velocity format has a defined renewal contract. */
  if (is_wheel_frame(f) && f->data[0] == ZDT_CMD_SPEED &&
      (f->dlc != 7u || f->data[1] > 1u || f->data[5] || f->data[6] != ZDT_CHECK))
    return false;
  uint8_t a = moving_wheel(f);
#if RC_ENCODER_MANUAL
  if (a && (f->data[2] || f->data[3]>120u || f->data[4]!=10u)) return false;
  if (is_wheel_frame(f) && f->dlc==5u && f->data[0]==0xf3u && f->data[2] &&
      ((motion_mask[0]&0x1eu) || !EncoderPort_MayEnable(HAL_GetTick()))) return false;
#endif
  if (a && (wheel_expired || !OpsPort_DriveReady(HAL_GetTick()))) return false;
  if (!ctx_push(f)) { status_latch |= 0x02u; return false; }
  if (a) wheel_at[a-1] = HAL_GetTick();
  if (a || !is_wheel_frame(f) || f->data[0] == ZDT_CMD_POS) motion_track(f);
  return true;
}
bool CanBridge_PriorityStop(uint8_t address)
{
  if(!can_open||address==0)return false;
  motion_mask[address>>5]|=1u<<(address&31u);
  failsafe_stop_all();
  return (motion_mask[address>>5]&(1u<<(address&31u)))==0;
}
bool CanBridge_PriorityStopWheels(void)
{
  if(!can_open)return false;
  motion_mask[0]|=0x1eu;
  failsafe_stop_all();
  return (motion_mask[0]&0x1eu)==0;
}

bool CanBridge_SendReadRequest(uint8_t address)
{
  if (!can_open || address < 1u || address > 4u ||
      (uint32_t)(HAL_GetTick() - last_host_ms) >= HOST_TIMEOUT_MS ||
      ctx_head != ctx_tail || HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) < 3u) return false;
  CanFrame_t f = { .id = (uint32_t)address << 8, .ext = 1, .dlc = 2,
                   .data = {0x36u, 0x6bu} };
  uint16_t slot=ctx_head;
  if (!ctx_push(&f)) return false;
  ctx_observer[slot]=true;
  return true; /* Deliberately bypass motion_track and host heartbeat. */
}

bool CanBridge_Peek(CanFrame_t *out)
{
  if (crx_tail == crx_head) return false;
  *out = *(const CanFrame_t *)&crx_q[crx_tail];
  return true;
}

void CanBridge_Pop(void)
{
  if (crx_tail == crx_head) return;
  crx_tail = (uint16_t)((crx_tail + 1u) % CRX_N);
}

void CanBridge_NoteHostActivity(void) { last_host_ms = HAL_GetTick(); }

void CanBridge_Service(void)
{
  if (!can_open) return;

  check_wheel_deadlines();
  /* 邮箱超时：电机不应答时放弃该帧，不无限重试 */
  static const uint32_t MB[3] = { CAN_TX_MAILBOX0, CAN_TX_MAILBOX1, CAN_TX_MAILBOX2 };
  for (unsigned i = 0; i < 3; i++) {
    if (!mb_busy[i]) continue;
    if (HAL_CAN_IsTxMessagePending(&hcan1, MB[i]) == 0u) {
      mb_busy[i] = false;            /* 已发出或已放弃，统计在回调里 */
    } else if ((HAL_GetTick() - mb_start[i]) > TX_MAILBOX_TIMEOUT_MS) {
      HAL_CAN_AbortTxRequest(&hcan1, MB[i]);
      mb_busy[i] = false;
      stats.tx_abort++;
      status_latch |= 0x80u;
    }
  }

  /* 有空邮箱就继续发 */
  while (ctx_tail != ctx_head && HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) > 0u) {
    check_wheel_deadlines();
    if (ctx_observer[ctx_tail] &&
        (uint32_t)(HAL_GetTick() - last_host_ms) >= HOST_TIMEOUT_MS) {
      ctx_tail=(uint16_t)((ctx_tail+1u)%CTX_N);
      continue;
    }
    const CanFrame_t *f = &ctx_q[ctx_tail];
    CAN_TxHeaderTypeDef hdr = {0};
    hdr.IDE = f->ext ? CAN_ID_EXT : CAN_ID_STD;
    hdr.StdId = f->ext ? 0u : f->id;
    hdr.ExtId = f->ext ? f->id : 0u;
    hdr.RTR = f->rtr ? CAN_RTR_REMOTE : CAN_RTR_DATA;
    hdr.DLC = f->dlc;
    hdr.TransmitGlobalTime = DISABLE;

    uint32_t mailbox = 0;
    if (HAL_CAN_AddTxMessage(&hcan1, &hdr, (uint8_t *)f->data, &mailbox) != HAL_OK) break;

    track_submission(f);
    for (unsigned i = 0; i < 3; i++) {
      if (MB[i] == mailbox) { mb_busy[i] = true; mb_start[i] = HAL_GetTick(); mb_mailbox[i] = mailbox; }
    }
    ctx_tail = (uint16_t)((ctx_tail + 1u) % CTX_N);
  }

  /* 主机静默超时 -> 停车 */
  if (motion_any() && (HAL_GetTick() - last_host_ms) > HOST_TIMEOUT_MS) {
    failsafe_stop_all();
  }
}

const CanBridge_Stats_t *CanBridge_Stats(void) { return &stats; }

uint8_t CanBridge_TakeStatusLatch(void)
{
  uint8_t v = status_latch;
  status_latch = 0;
  return v;
}

/* ------------------------------- HAL 回调 ------------------------------- */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
  CAN_RxHeaderTypeDef hdr;
  uint8_t data[8];
  while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0u) {
    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &hdr, data) != HAL_OK) break;
    /* Independent observer: PC report backpressure must not consume odometry. */
    NavIo_OnCanRx(hdr.IDE == CAN_ID_EXT ? hdr.ExtId : hdr.StdId,
                  hdr.IDE == CAN_ID_EXT, hdr.RTR == CAN_RTR_REMOTE,
                  (uint8_t)hdr.DLC, data, HAL_GetTick());
    uint16_t next = (uint16_t)((crx_head + 1u) % CRX_N);
    if (next == crx_tail) { stats.rx_dropped++; continue; }
    volatile CanFrame_t *f = &crx_q[crx_head];
    f->ext = (hdr.IDE == CAN_ID_EXT) ? 1u : 0u;
    f->rtr = (hdr.RTR == CAN_RTR_REMOTE) ? 1u : 0u;
    f->id = f->ext ? hdr.ExtId : hdr.StdId;
    f->dlc = (uint8_t)(hdr.DLC > 8u ? 8u : hdr.DLC);
    f->received_ms = HAL_GetTick();
    for (unsigned i = 0; i < 8; i++) f->data[i] = data[i];
    crx_head = next;
  }
}

void HAL_CAN_RxFifo0FullCallback(CAN_HandleTypeDef *hcan)
{
  (void)hcan;
  stats.rx_dropped++;
}

void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *hcan) { (void)hcan; stats.tx_ok++; }
void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *hcan) { (void)hcan; stats.tx_ok++; }
void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *hcan) { (void)hcan; stats.tx_ok++; }
void HAL_CAN_TxMailbox0AbortCallback(CAN_HandleTypeDef *hcan) { (void)hcan; stats.tx_fail++; }
void HAL_CAN_TxMailbox1AbortCallback(CAN_HandleTypeDef *hcan) { (void)hcan; stats.tx_fail++; }
void HAL_CAN_TxMailbox2AbortCallback(CAN_HandleTypeDef *hcan) { (void)hcan; stats.tx_fail++; }

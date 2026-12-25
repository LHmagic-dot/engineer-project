/**
  ******************************************************************************
  * @file    can_bridge.h
  * @brief   CAN1 收发（PB9 发 / PB8 收，500 kbit/s），面向张大头 X42S 车轮电机
  *
  * 发送走软件队列 + 三个硬件邮箱，不阻塞主循环。电机无应答时邮箱会卡住，
  * 超过 TX_MAILBOX_TIMEOUT_MS 主动放弃该帧，不无限重发。
  *
  * 掉线保护：记住被下过运动指令的电机地址，主机静默或通道关闭时
  * 给这些地址补发 "FE 98 00 6B"（立即停止）。上电不主动发任何帧。
  ******************************************************************************
  */
#ifndef __CAN_BRIDGE_H__
#define __CAN_BRIDGE_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct {
  uint32_t id;
  uint8_t ext;      /* 1 = 扩展帧 */
  uint8_t rtr;      /* 1 = 远程帧 */
  uint8_t dlc;
  uint8_t data[8];
  uint32_t received_ms; /* RX interrupt timestamp, not PC forwarding time. */
} CanFrame_t;

void CanBridge_Init(void);

/** 打开 CAN 通道（启动 HAL_CAN + 全通过滤波器 + 接收中断） */
bool CanBridge_Open(void);
/** 关闭通道：先补发停止帧，再停 CAN */
void CanBridge_Close(void);
bool CanBridge_IsOpen(void);
/** Bits 1..4: expired wheel commands. Nonzero F6 blocked until close/open. */
uint8_t CanBridge_WheelTimeoutMask(void);
bool CanBridge_OpsTrip(void);
/* Bits 1..4, submitted nonzero commands only. Expires independently of braking. */
uint8_t CanBridge_RecentWheelMask(uint32_t now);
/* Validated 0x35 samples, main loop only. Braking never renews a command. */
void CanBridge_ObserveWheelSpeed(unsigned address,uint16_t rpm,bool reverse,uint32_t received_ms);
uint8_t CanBridge_BrakingWheelMask(uint32_t now);

/** 把帧放入发送队列；队列满返回 false */
bool CanBridge_Send(const CanFrame_t *f);
/** Abort queued motion and enqueue stops; success is submission, not physical stop. */
bool CanBridge_PriorityStop(uint8_t address);
bool CanBridge_PriorityStopWheels(void);
/** Low-priority 0x36 read only. Never refreshes PC activity or motor motion state. */
bool CanBridge_SendReadRequest(uint8_t address);
/** Diagnostic only: enqueue volatile Ki=10/20 for wheels 1..4 with measured
 * baseline Kp=18000, Kd=1024000. True means queued, not acknowledged/applied.
 * Caller must establish fresh standstill and verify all four PID readbacks. */
bool CanBridge_SetWheelKi(uint8_t ki);
/** Fixed RAM-only baseline(0), Ki-half(1), Kd75(2), Kd125(3), Kp75(4), Kp125(5). */
bool CanBridge_SetWheelPidPreset(uint8_t preset);
/** Save only the validated fixed preset 5, with the same idle caller contract. */
bool CanBridge_SaveWheelPidPreset5(void);
/** 复制队首的帧但不移除；无数据返回 false */
bool CanBridge_Peek(CanFrame_t *out);
/** 移除队首的帧，配合 Peek 使用：上报成功后才丢弃 */
void CanBridge_Pop(void);

/** 主循环调用：推进发送队列、处理邮箱超时、检查主机静默 */
void CanBridge_Service(void);

/** 主机活动打点，用于掉线保护计时 */
void CanBridge_NoteHostActivity(void);

typedef struct {
  uint32_t tx_ok;
  uint32_t tx_fail;
  uint32_t tx_abort;
  uint32_t tx_queue_full;
  uint32_t rx_dropped;
  uint32_t failsafe_count;
} CanBridge_Stats_t;

const CanBridge_Stats_t *CanBridge_Stats(void);
uint8_t CanBridge_TakeStatusLatch(void);

#ifdef __cplusplus
}
#endif

#endif /* __CAN_BRIDGE_H__ */

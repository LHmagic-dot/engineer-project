/**
  ******************************************************************************
  * @file    slcan.h
  * @brief   USART1 上的 slcan(LAWICEL) ASCII 协议，供 PC 端控制四个车轮电机
  *
  * 命令以 '\r' 结尾：
  *   S6                选 500 kbit/s（本固件只支持这一档）  -> "\r"
  *   O / C             打开 / 关闭 CAN 通道                  -> "\r"
  *   Tiiiiiiiildd..    发扩展帧                              -> "Z\r"
  *   tiiildd..         发标准帧                              -> "z\r"
  *   V / N / F         版本 / 序列号 / 状态标志
  *   Q?                只读任务预览，last_ok 仅指最近一帧载荷，auto=0
  *   E                 扩展诊断（本固件自定义）
  *   空行              保活，不回复
  * 出错回一个 BEL(0x07)。收到的 CAN 帧上报为 "Tiiiiiiiildd..\r"。
  ******************************************************************************
  */
#ifndef __SLCAN_H__
#define __SLCAN_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

void Slcan_Init(void);

/** 主循环调用：解析 PC 命令、把收到的 CAN 帧上报给 PC */
void Slcan_Service(void);

#ifdef __cplusplus
}
#endif

#endif /* __SLCAN_H__ */

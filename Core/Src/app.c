/**
  ******************************************************************************
  * @file    app.c
  * @brief   应用层：树莓派串口桥 + X42S 车轮 CAN 桥
  *
  * 主循环的顺序：先服务树莓派（回 OK 要快），再处理 PC 的 slcan 命令，
  * 最后推进 CAN 发送队列和掉线保护。三者都不阻塞。
  ******************************************************************************
  */
#include "app.h"
#include "can_bridge.h"
#include "pi_link.h"
#include "slcan.h"
#include "uart_io.h"
#include "tjc6_screen.h"
#include "nav_io.h"
#include "ops_port.h"
#include "mechanism_app.h"
#include "board_CAN2_1M_X35_ID5_X28_ID6_DM4310_MANUAL_JOG.h"

#include "competition_task.h"
#include <stdio.h>

_Static_assert((int)FRAME_DATA_LEN == TASK_CODE_LEN, "Pi payload size mismatch");
static CompetitionTask preview;
static uint32_t rejected;
static bool last_valid;

static void on_pi_frame(const uint8_t *data)
{
  last_valid = CompetitionTask_Parse(&preview, data, FRAME_DATA_LEN);
  if (!last_valid) {
    ++rejected;
    return;
  }
  (void)Tjc6_SetTask(preview.code);
}

void App_ReportTask(void)
{
  char line[112];
  (void)snprintf(line, sizeof line,
      "Q,last_ok=%u,rejected=%lu,code=%s,stack=%u%u%u,auto=0\r",
      (unsigned)last_valid, (unsigned long)rejected, preview.code[0] ? preview.code : "-",
      (unsigned)preview.batch[1][0].storage_slot, (unsigned)preview.batch[1][1].storage_slot,
      (unsigned)preview.batch[1][2].storage_slot);
  Uart1_Puts(line);
}

void App_Init(void)
{
  preview = (CompetitionTask){0};
  rejected = 0;
  last_valid = false;
  UartIo_Init();
  CanBridge_Init();
  Slcan_Init();
  PiLink_Init(on_pi_frame);
  Tjc6_Init();
  if(RC_LEGACY_IMU_ENABLED)NavIo_Init();
  Mechanism_Init();
  OpsPort_Init();

  Uart1_Puts("[BOOT] PiBridge ready: PI=USART2 115200, CAN1=500k (PB9/PB8)\r\n");
}

void App_Loop(void)
{
  PiLink_Service();     /* 树莓派优先：组帧、回 OK、转发显示 */
  OpsPort_Service();
  Mechanism_Service();
  Slcan_Service();      /* PC 侧：slcan 命令、CAN 帧上报 */
  CanBridge_Service();  /* 发送队列、邮箱超时、掉线保护 */
  if(RC_LEGACY_IMU_ENABLED)NavIo_Service();
  Tjc6_Service();       /* Lowest-priority display service; no motor commands. */
}

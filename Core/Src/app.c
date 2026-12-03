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
#include "mechanism_app.h"
#include "board_CAN2_1M_X35_ID5_X28_ID6_DM4310_MANUAL_JOG.h"

/** 收到树莓派有效帧时的业务钩子。
 *  目前只做回 OK 和转发显示（在 pi_link 内完成），这里留作后续接入
 *  任务指令解析（例如把搬运指令转成车轮速度）。 */
static void on_pi_frame(const uint8_t *data)
{
  char task[16];
  for(unsigned i=0;i<15;i++)task[i]=(char)data[i];
  task[15]=0;
  (void)Tjc6_SetTask(task); /* Valid 15-character QR codes only; no motor action. */
  /* USER CODE: 在此解析 15 字节载荷，下发电机指令等 */
}

void App_Init(void)
{
  UartIo_Init();
  CanBridge_Init();
  Slcan_Init();
  PiLink_Init(on_pi_frame);
  Tjc6_Init();
  if(RC_LEGACY_IMU_ENABLED)NavIo_Init();
  Mechanism_Init();

  Uart1_Puts("[BOOT] PiBridge ready: PI=USART2 115200, CAN1=500k (PB9/PB8)\r\n");
}

void App_Loop(void)
{
  PiLink_Service();     /* 树莓派优先：组帧、回 OK、转发显示 */
  Mechanism_Service();
  Slcan_Service();      /* PC 侧：slcan 命令、CAN 帧上报 */
  CanBridge_Service();  /* 发送队列、邮箱超时、掉线保护 */
  if(RC_LEGACY_IMU_ENABLED)NavIo_Service();
  Tjc6_Service();       /* Lowest-priority display service; no motor commands. */
}

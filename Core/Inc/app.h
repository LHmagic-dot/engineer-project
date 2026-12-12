/**
  ******************************************************************************
  * @file    app.h
  * @brief   应用层入口：在 main.c 的 USER CODE 区调用，便于 CubeMX 重新生成
  ******************************************************************************
  */
#ifndef __APP_H__
#define __APP_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Q? reports the last valid preview and validity of the latest payload.
 * Main loop only. Never authorizes motion or increments execution counts. */
void App_ReportTask(void);

/** 外设初始化完成后调用一次 */
void App_Init(void);

/** 在 while(1) 里反复调用，内部不阻塞 */
void App_Loop(void);

#ifdef __cplusplus
}
#endif

#endif /* __APP_H__ */

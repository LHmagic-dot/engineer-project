#ifndef NAV_IO_H
#define NAV_IO_H
#include "main.h"
#include "nav_core.h"
typedef struct {
 uint32_t uart_errors,uart_overruns,uart_restarts,imu_errors,imu_timeouts;
 uint32_t imu_samples,can_overruns,can_queries,imu_last_ms;
 uint32_t bus_clears,bus_failures;
 uint32_t flow_frames,flow_bad_checksum,flow_duplicates,flow_restarts;
 uint32_t calibration_required;
 uint8_t imu_version[3];
} NavIoDiagnostics;
extern NavState g_nav;
extern volatile NavOutput g_nav_output;
extern volatile NavImu g_nav_raw_imu;
extern volatile NavIoDiagnostics g_nav_diag;
void NavIo_Init(void);
void NavIo_Service(void);
void NavIo_OnCanRx(uint32_t id,uint8_t ext,uint8_t rtr,uint8_t dlc,const uint8_t *data,uint32_t now);
void NavIo_UartError(UART_HandleTypeDef *uart);
void NavIo_PrintDiagnostics(void);
void NavIo_PrintRaw(void);
void NavIo_PrintSensors(void);
void NavIo_ResetOrigin(void);
#endif

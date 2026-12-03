#ifndef TJC6_SCREEN_H
#define TJC6_SCREEN_H
#include "main.h"
typedef struct {
    uint32_t magic,stage,baud,rate_index,tick,rx_bytes,tx_bytes,uart_errors;
    uint32_t reply_sequence,ack_count,error_replies,numeric_value,scan_done;
    uint32_t tx_commands,rx_overflow,batch_errors;
    char model[80];char last_reply[160];
    uint32_t locked,view,frames,touch_ignored,page_id,page_changes,ack_timeouts,command_failures;
    uint32_t task_valid,counts_valid,renderer_step,pending_kind;
} tjc6_diagnostics_t;
typedef struct {
    uint32_t request,response,status,command,pick,place,completed,returned;
    char task[16];
} tjc6_control_t;
extern volatile tjc6_diagnostics_t g_tjc6_diag;
extern volatile tjc6_control_t g_tjc6_control;
/* All application APIs run in main/task context. Unknown results are never invented. */
int Tjc6_SetTask(const char *task);
int Tjc6_SetCounts(uint32_t pick,uint32_t place);
int Tjc6_ShowResults(int completed,int returned);
void Tjc6_ShowTask(void);
void Tjc6_Init(void);
void Tjc6_Service(void);
void Tjc6_TxComplete(void);
void Tjc6_Error(void);
#endif

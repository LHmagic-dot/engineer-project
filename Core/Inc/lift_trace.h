#ifndef LIFT_TRACE_H
#define LIFT_TRACE_H
#include <stdint.h>
#include <stdbool.h>
/* RAM only. No motor command, enable, calibration, unlock or reset operations. */
typedef struct {
 uint32_t magic,id,start,end,active,reason,total,trigger,requested,received;
 uint32_t esr,esr_at,peak_rec,peak_tec,trip_at,trigger_at;
} LT_Info;
bool MP_LiftTraceStart(uint32_t now);
void MP_LiftTraceEnd(uint32_t now);
void MP_LiftTracePoll(uint32_t now);
bool MP_LiftTraceUnsafe(void);
const LT_Info *MP_LiftTraceInfo(void);
#endif

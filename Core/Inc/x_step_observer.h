#ifndef X_STEP_OBSERVER_H
#define X_STEP_OBSERVER_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t at[12];
    int64_t position[12];
    uint8_t count;
    uint8_t next;
    bool valid;
    int16_t rpm10;
} XO_State;

void XO_Reset(XO_State *state);
/* Non-null state required. Position is X firmware 0x36 signed magnitude in
 * 0.1 degree counts; at is its local uint32 millisecond receive timestamp.
 * Duplicate timestamps are ignored. A gap >=500ms or backwards time resets
 * the history; natural uint32 wrap is supported. valid describes a position
 * window aged 250..450ms, with rpm10 rounded and saturated to +/-30000.
 * Without such a window valid=false and rpm10=0. Callers must check valid. */
void XO_Update(XO_State *state, uint32_t magnitude, bool negative, uint32_t at);

#endif

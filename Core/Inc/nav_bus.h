#ifndef NAV_BUS_H
#define NAV_BUS_H
#include <stdbool.h>
#include <stdint.h>
enum {NAV_BUS_IDLE,NAV_BUS_CLEARING,NAV_BUS_READY,NAV_BUS_STUCK};
typedef struct {
 uint32_t started_ms,next_ms;
 uint8_t status,phase,pulses;
 bool scl_release,sda_release;
} NavBusClear;
void Nav_BusBegin(NavBusClear*,uint32_t now);
void Nav_BusTick(NavBusClear*,uint32_t now,bool scl_high,bool sda_high);
#endif

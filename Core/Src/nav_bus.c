#include "nav_bus.h"
#include <string.h>

void Nav_BusBegin(NavBusClear *b,uint32_t now){
 memset(b,0,sizeof *b);b->started_ms=b->next_ms=now;
 b->status=NAV_BUS_CLEARING;b->scl_release=b->sda_release=true;
}
void Nav_BusTick(NavBusClear *b,uint32_t now,bool scl,bool sda){
 if(b->status!=NAV_BUS_CLEARING)return;
 if((uint32_t)(now-b->started_ms)>=40u){b->status=NAV_BUS_STUCK;b->scl_release=b->sda_release=true;return;}
 if((int32_t)(now-b->next_ms)<0)return;
 b->next_ms=now+1;
 switch(b->phase){
 case 0:
  if(!scl)break; /* Release, never actively drive a line high. */
  if(sda){b->status=NAV_BUS_READY;break;}
  b->scl_release=false;b->phase=1;break;
 case 1:b->scl_release=true;b->phase=2;break;
 case 2:
  if(!scl)break;
  b->pulses++;b->scl_release=false;
  if(sda||b->pulses>=9){b->sda_release=false;b->phase=3;}
  else b->phase=1;
  break;
 case 3:b->scl_release=true;b->phase=4;break;
 case 4:if(scl){b->sda_release=true;b->phase=5;}break;
 case 5:b->status=(scl&&sda)?NAV_BUS_READY:NAV_BUS_STUCK;break;
 default:b->status=NAV_BUS_STUCK;b->scl_release=b->sda_release=true;break;
 }
}

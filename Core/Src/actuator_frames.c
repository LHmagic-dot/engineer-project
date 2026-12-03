#include "actuator_frames.h"
bool AF_ZdtXSpeed(int16_t rpm10,uint16_t acc,uint8_t out[8]){
 if(!out||rpm10 < -30000||rpm10>30000)return false;
 unsigned mag=(unsigned)(rpm10<0 ? -rpm10:rpm10);
 out[0]=0xf6;out[1]=(uint8_t)(rpm10<0);out[2]=(uint8_t)(acc>>8);out[3]=(uint8_t)acc;
 out[4]=(uint8_t)(mag>>8);out[5]=(uint8_t)mag;out[6]=0;out[7]=0x6b;return true;
}
bool AF_ZdtXReadSpeed(const uint8_t *d,uint8_t n,int16_t *rpm10){
 if(!d||!rpm10||n!=5||d[0]!=0x35||d[1]>1||d[4]!=0x6b)return false;
 unsigned mag=((unsigned)d[2]<<8)|d[3];if(mag>30000)return false;
 *rpm10=(int16_t)(d[1]?-(int)mag:(int)mag);return true;
}
bool AF_ZdtHealthy(uint8_t h,uint8_t m){
 /* Oac_TF (bit7) is a user-set power-cycle marker, NOT a fault (manual p73). */
 return (h&0x3fu)==3u && (m&0x0du)==1u;
}
bool AF_ContinuousPwm(uint16_t neutral,uint16_t span,int16_t effort,uint16_t *out){
 if(!out||neutral<1000||neutral>2000||span==0||span>250||effort < -1000||effort>1000)return false;
 int value=(int)neutral+(int)span*effort/1000;
 if(value<900||value>2100)return false;
 *out=(uint16_t)value;return true;
}

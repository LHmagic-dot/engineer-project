#include "mechanism_remote.h"
#include "actuator_frames.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static unsigned writes; static int effort; static bool fail;
static bool output(void *ctx,unsigned axis,int16_t value){(void)ctx;(void)axis;writes++;effort=value;return !fail;}
static MR_State init(uint32_t now){MR_State s;MR_Config c={0x3f,150,2000,output,0};MR_Init(&s,c);assert(!s.armed && writes==0);assert(MR_Arm(&s,now));return s;}
int main(void){
 /* A fresh continuous lease may outlive the legacy jog, but never its watchdog. */
 for(unsigned a=0;a<3;a++){
  MR_State h;MR_Config cfg={0x3f,150,2000,output,0};MR_Init(&h,cfg);assert(MR_Arm(&h,0));
  for(unsigned t=0;t<=10000;t+=40)assert(MR_Hold(&h,(uint16_t)(t/40+1),a,250,t));
  assert(h.armed&&!h.fault);MR_Poll(&h,10149,0,0);assert(h.armed);
  MR_Poll(&h,10150,0,0);assert(h.fault&&!h.armed&&effort==0);
  assert(h.fault_reason==MR_COMMAND_TIMEOUT&&h.fault_at==10150&&h.fault_axis==a);
  MR_Poll(&h,10200,0,0);assert(h.fault_at==10150);assert(MR_Reset(&h));
  assert(h.fault_reason==MR_FAULT_NONE&&h.fault_at==0&&h.fault_axis==255);
 }
 {MR_State h;MR_Config cfg={0x3f,150,2000,output,0};MR_Init(&h,cfg);assert(MR_Arm(&h,0));
  assert(!MR_Hold(&h,1,MR_GRIPPER,250,0));assert(MR_Hold(&h,1,MR_LIFT,250,0));
  assert(!MR_Hold(&h,2,MR_LIFT,-250,40));assert(!h.armed&&effort==0);
  assert(MR_Arm(&h,50));assert(MR_Hold(&h,1,MR_LIFT,250,50));
  assert(!MR_Jog(&h,2,MR_LIFT,250,90));assert(!h.armed&&effort==0);
 }
 writes=0;
 MR_State s=init(0);
 assert(MR_Jog(&s,1,MR_LIFT,100,1));assert(effort==100);
 assert(!MR_Jog(&s,1,MR_LIFT,100,2));assert(!MR_Jog(&s,0,MR_LIFT,100,2));
 assert(!MR_Jog(&s,2,MR_EXTEND,100,2));
 MR_Poll(&s,150,0,0);assert(s.armed);MR_Poll(&s,151,0,0);assert(s.fault && !s.armed && effort==0);
 assert(!MR_Jog(&s,3,MR_LIFT,100,152));assert(MR_Reset(&s));
 assert(MR_Arm(&s,160));assert(MR_Jog(&s,65535,MR_LIFT,100,161));
 assert(MR_Jog(&s,0,MR_LIFT,100,162));MR_Poll(&s,163,0,1u<<MR_LIFT);assert(s.fault && effort==0);
 assert(s.fault_reason==MR_POSITIVE_LIMIT&&s.fault_axis==MR_LIFT&&s.fault_at==163);
 assert(MR_Reset(&s));assert(MR_Arm(&s,200));assert(MR_Jog(&s,1,MR_LIFT,-100,201));
 MR_Poll(&s,202,0,1u<<MR_LIFT);assert(s.armed);MR_Poll(&s,203,1u<<MR_LIFT,0);assert(s.fault);
 assert(s.fault_reason==MR_NEGATIVE_LIMIT&&s.fault_at==203);
 assert(MR_Reset(&s));assert(MR_Arm(&s,300));assert(MR_Jog(&s,1,MR_TRIM,100,301));
 fail=true;MR_Stop(&s,302);assert(s.fault && s.stop_pending_mask);assert(!MR_Reset(&s));
 assert(s.fault_reason==MR_STOP_OUTPUT_FAILED&&s.fault_axis==MR_TRIM&&s.fault_at==302);
 fail=false;MR_Poll(&s,303,0,0);assert(!s.stop_pending_mask);assert(MR_Reset(&s));
 assert(MR_Arm(&s,400));assert(MR_Jog(&s,1,MR_GRIPPER,200,401));
 assert(!MR_Jog(&s,2,MR_GRIPPER,200,551));assert(s.fault && effort==0);
 assert(MR_Reset(&s));assert(MR_Arm(&s,600));assert(MR_Jog(&s,1,MR_GRIPPER,200,601));
 for(unsigned t=701,n=2;t<2601;t+=100,n++)assert(MR_Jog(&s,(uint16_t)n,MR_GRIPPER,200,t));
 MR_Poll(&s,2601,0,0);assert(s.fault && effort==0);
 assert(s.fault_reason==MR_JOG_TIMEOUT&&s.fault_at==2601);
 assert(MR_Reset(&s));assert(MR_Arm(&s,0xfffffff0u));assert(MR_Jog(&s,1,MR_TRIM,100,0xfffffff1u));
 MR_Poll(&s,0x20,0,0);assert(s.armed);MR_Poll(&s,0x87,0,0);assert(s.fault);
 assert(MR_Reset(&s));assert(MR_Arm(&s,10));assert(MR_Jog(&s,1,MR_TRIM,100,11));
 assert(MR_Jog(&s,2,MR_TRIM,0,12));assert(!s.armed && effort==0);
 assert(s.fault_reason==MR_FAULT_NONE);assert(MR_Arm(&s,20));fail=true;
 assert(!MR_Hold(&s,1,MR_YAW,250,21));
 assert(s.fault_reason==MR_OUTPUT_FAILED&&s.fault_axis==MR_YAW&&s.fault_at==21);fail=false;MR_Poll(&s,22,0,0);assert(MR_Reset(&s));
 MR_Config invalid={0,150,2000,output,0};MR_Init(&s,invalid);assert(!MR_Arm(&s,0));
 invalid.ready_mask=0x3f;invalid.command_timeout_ms=0;MR_Init(&s,invalid);assert(!MR_Arm(&s,0));
 uint8_t bytes[8];assert(AF_ZdtXSpeed(-25,50,bytes));
 const uint8_t expected[]={0xf6,1,0,50,0,25,0,0x6b};assert(memcmp(bytes,expected,8)==0);
 assert(AF_ZdtXSpeed(123,0x1234,bytes));assert(bytes[1]==0&&bytes[2]==0x12&&bytes[3]==0x34&&bytes[4]==0&&bytes[5]==123);
 assert(AF_ZdtXSpeed(30000,1,bytes));assert(!AF_ZdtXSpeed(30001,1,bytes));assert(!AF_ZdtXSpeed(-30001,1,bytes));
 assert(AF_ZdtXSpeed(0,50,bytes)&&bytes[4]==0&&bytes[5]==0);assert(!AF_ZdtXSpeed(1,2,0));
 int16_t rpm10=999;const uint8_t speed[]={0x35,1,0,25,0x6b};
 assert(AF_ZdtXReadSpeed(speed,5,&rpm10)&&rpm10==-25);assert(!AF_ZdtXReadSpeed(speed,4,&rpm10));
 const uint8_t bad_speed[]={0x35,2,0,25,0x6b};assert(!AF_ZdtXReadSpeed(bad_speed,5,&rpm10));
 assert(AF_ZdtHealthy(3,1));assert(!AF_ZdtHealthy(3,0));assert(AF_ZdtHealthy(3,0x81));assert(!AF_ZdtHealthy(0x13,1));
 assert(!AF_ZdtHealthy(3,0x0d));assert(!AF_ZdtHealthy(7,1));
 uint16_t pwm;
 assert(AF_ContinuousPwm(1500,100,1000,&pwm)&&pwm==1600);
 assert(AF_ContinuousPwm(1500,100,-1000,&pwm)&&pwm==1400);
 assert(!AF_ContinuousPwm(0,100,100,&pwm));assert(!AF_ContinuousPwm(1500,100,1001,&pwm));
 puts("PASS mechanism deadman, sequence, limits, duration, stop retry, wrap, codecs");return 0;
}

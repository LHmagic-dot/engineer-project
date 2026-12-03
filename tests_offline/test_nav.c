#include "nav_core.h"
#include "nav_bus.h"
#include "nav_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#undef assert
#define assert(x) do { if(!(x)) { fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#x);exit(1); } } while(0)

static void u32(uint8_t *p,uint32_t x){for(unsigned i=0;i<4;i++)p[i]=(uint8_t)(x>>(8*i));}
static void i16(uint8_t *p,int16_t x){p[0]=(uint8_t)x;p[1]=(uint8_t)((uint16_t)x>>8);}
static void frame(uint8_t *b,uint32_t t,int16_t x,int16_t y){
 memset(b,0,27);b[0]=0xef;b[1]=0x0f;b[3]=0x51;b[5]=20;
 u32(b+6,t);u32(b+10,200);b[16]=1;i16(b+18,x);i16(b+20,y);
 b[22]=100;b[23]=1;for(unsigned i=0;i<26;i++)b[26]=(uint8_t)(b[26]+b[i]);
}
static void protocol_tests(void){
 NavMicoParser p={0};NavFlow f={0};uint8_t b[27];frame(b,100,-200,100);
 for(unsigned i=0;i<26;i++)assert(!Nav_MicoByte(&p,b[i],50,&f));
 assert(Nav_MicoByte(&p,b[26],50,&f));
 assert(f.flow_x==-200 && f.flow_y==100 && f.distance_mm==200);
 assert(f.sample_ms==50 && f.device_ms==100 && f.flow_status==1);
 unsigned n=0;for(unsigned i=0;i<27;i++)n+=Nav_MicoByte(&p,b[i],60,&f);
 assert(n==0 && p.duplicates==1);
 frame(b,120,0,0);b[26]^=1;
 for(unsigned i=0;i<27;i++)assert(!Nav_MicoByte(&p,b[i],70,&f));
 frame(b,140,0,0);n=0;for(unsigned i=0;i<27;i++)n+=Nav_MicoByte(&p,b[i],80,&f);
 assert(n==1 && p.bad_checksum>=1);
 int64_t counts;uint8_t d[]={0x36,1,0,1,0,0,0x6b};
 assert(Nav_DecodeEncoder(d,7,&counts) && counts==-65536);
 d[6]=0;assert(!Nav_DecodeEncoder(d,7,&counts));
 uint8_t imu[34]={0};float one=1.0f;memcpy(imu+18,&one,4);i16(imu+4,2048);NavImu im;
 assert(Nav_DecodeImu(imu,34,10,&im));assert(im.accel_g[2]>0.99f);
 memset(imu,0,sizeof imu);assert(!Nav_DecodeImu(imu,34,10,&im));
}
static NavConfig cfg(void){
 NavConfig c;Nav_DefaultConfig(&c);c.calibrated=true;
 c.radius_m=0.05f;c.half_length_m=0.15f;c.half_width_m=0.15f;
 c.flow_rx_m=0.02f;c.flow_ry_m=0.01f;
 for(unsigned i=0;i<4;i++)c.wheel_sign[i]=1;
 return c;
}
static void kinematics_tests(void){
 NavConfig c=cfg();float v[4]={1,1,1,1},x,y,w;
 assert(Nav_WheelKinematics(&c,v,&x,&y,&w));assert(fabsf(x-1)<1e-5f && fabsf(y)<1e-5f);
 v[0]=-1;v[1]=1;v[2]=1;v[3]=-1;
 assert(Nav_WheelKinematics(&c,v,&x,&y,&w));assert(fabsf(y-1)<1e-5f && fabsf(x)<1e-5f);
 v[0]=-0.3f;v[1]=0.3f;v[2]=-0.3f;v[3]=0.3f;
 assert(Nav_WheelKinematics(&c,v,&x,&y,&w));assert(fabsf(w-1)<1e-5f);
 c.radius_m=0;assert(!Nav_ConfigValid(&c));
}
static void input(NavState *s,uint32_t t,float wheel,float flow,bool valid){
 NavImu m={.sample_ms=t,.q={1,0,0,0}};Nav_PushImu(s,&m);
 NavWheelMotion w={.ms=t,.valid=true,.vx=wheel};
 for(unsigned i=0;i<4;i++)w.wheel[i]=wheel;
 s->motion=w;s->motions[s->wi]=w;s->wi=(uint8_t)((s->wi+1)%NAV_HISTORY);
 NavFlow f={.sample_ms=t,.device_ms=t,.distance_mm=200,.flow_x=(int16_t)lroundf(flow*500),
  .quality=100,.tof_status=1,.flow_status=valid?1:0};Nav_PushFlow(s,&f);
}
static void fusion_tests(void){
 NavConfig c=cfg();c.flow_rx_m=c.flow_ry_m=0;NavState s;Nav_Init(&s,&c);
 for(uint32_t t=100;t<=1100;t+=20){input(&s,t,1,1,true);Nav_Step(&s,t);}
 assert(fabsf(s.out.x_m-1)<0.002f && fabsf(s.out.y_m)<0.001f);
 assert((s.out.flags&(NAV_FUSED|NAV_POSE_VALID))==(NAV_FUSED|NAV_POSE_VALID));
 input(&s,1120,1,1,false);Nav_Step(&s,1120);
 assert(!(s.out.flags&NAV_FLOW_VALID) && (s.out.flags&NAV_DEGRADED));
 float x=s.out.x_m;Nav_Step(&s,1500);
 assert(s.out.flags&NAV_CONTINUITY_LOST);assert(!(s.out.flags&NAV_POSE_VALID));assert(s.out.x_m==x);
 input(&s,1520,1,1,true);Nav_Step(&s,1520);assert(!(s.out.flags&NAV_POSE_VALID));
 Nav_Init(&s,&c);
 for(uint32_t t=100;t<=200;t+=20){input(&s,t,1,0,true);Nav_Step(&s,t);}
 assert(s.out.flags&NAV_SLIP);assert(fabsf(s.out.vx_mps)<0.001f);
 Nav_Step(&s,500);assert(s.out.flags&NAV_SLIP_UNKNOWN);
 c.calibrated=false;Nav_Init(&s,&c);input(&s,100,1,1,true);Nav_Step(&s,100);
 assert(s.out.flags&NAV_CAL_REQUIRED);assert(!(s.out.flags&NAV_POSE_VALID));assert(s.out.x_m==0);
}
static void wheel_tests(void){
 NavConfig c=cfg();NavState s;Nav_Init(&s,&c);
 for(unsigned i=0;i<4;i++)Nav_PushWheel(&s,i,0,100);
 assert(!s.motion.valid);
 for(unsigned i=0;i<4;i++)Nav_PushWheel(&s,i,10430,150);
 assert(s.motion.valid && fabsf(s.motion.vx-1)<0.001f);
 Nav_PushWheel(&s,0,10000000,200);assert(!s.motion.valid && s.out.encoder_jumps==1);
 Nav_InvalidateWheels(&s);for(unsigned i=0;i<4;i++)assert(!s.wheels[i].baseline);
}
static void stream_edge_tests(void){
 uint8_t b[27];NavFlow f;
 for(unsigned cut=0;cut<=27;cut++){
  NavMicoParser p={0};frame(b,100,-32768,32767);unsigned accepted=0;
  for(unsigned i=0;i<cut;i++)accepted+=Nav_MicoByte(&p,b[i],10,&f);
  for(unsigned i=cut;i<27;i++)accepted+=Nav_MicoByte(&p,b[i],11,&f);
  assert(accepted==1 && f.flow_x==-32768 && f.flow_y==32767);
 }
 for(unsigned cut=1;cut<27;cut++){
  NavMicoParser p={0};frame(b,100,0,0);unsigned accepted=0;
  for(unsigned i=0;i<cut;i++)Nav_MicoByte(&p,b[i],10,&f);
  frame(b,200,12,-6);for(unsigned i=0;i<27;i++)accepted+=Nav_MicoByte(&p,b[i],100,&f);
  assert(accepted==1 && f.device_ms==200);
 }
 NavMicoParser p={0};uint32_t random=1;
 for(unsigned i=0;i<10000;i++){random=random*1664525u+1013904223u;Nav_MicoByte(&p,(uint8_t)(random>>24),10,&f);assert(p.used<27);}
 frame(b,0xfffffff0u,1,2);for(unsigned i=0;i<27;i++)Nav_MicoByte(&p,b[i],20,&f);
 frame(b,10,1,2);for(unsigned i=0;i<27;i++)Nav_MicoByte(&p,b[i],40,&f);assert(!f.restarted);
 frame(b,1,1,2);for(unsigned i=0;i<27;i++)Nav_MicoByte(&p,b[i],60,&f);assert(f.restarted);
 uint8_t d[]={0x36,0,0xff,0xff,0xff,0xff,0x6b};int64_t count;
 assert(Nav_DecodeEncoder(d,7,&count)&&count==4294967295LL);
 d[1]=1;assert(Nav_DecodeEncoder(d,7,&count)&&count==-4294967295LL);
 d[1]=2;assert(!Nav_DecodeEncoder(d,7,&count));
}
static void gating_tests(void){
 NavConfig c=cfg();c.flow_rx_m=c.flow_ry_m=0;NavState s;Nav_Init(&s,&c);
 input(&s,100,1,1,true);s.flow.quality=0;Nav_Step(&s,100);assert(!(s.out.flags&NAV_FLOW_VALID));
 input(&s,120,1,1,true);s.flow.distance_mm=0;Nav_Step(&s,120);assert(!(s.out.flags&NAV_FLOW_VALID));
 input(&s,140,1,1,true);s.flow.tof_status=0;Nav_Step(&s,140);assert(!(s.out.flags&NAV_FLOW_VALID));
 input(&s,160,1,1,true);s.flow.sample_ms=10;Nav_Step(&s,160);assert(!(s.out.flags&NAV_FLOW_VALID));
 input(&s,180,1,1,true);s.attitudes[(s.ai+NAV_HISTORY-1)%NAV_HISTORY].gyro[0]=1;
 Nav_Step(&s,180);assert(!(s.out.flags&NAV_FLOW_VALID));
 c.imu_to_body[0]=-1;assert(!Nav_ConfigValid(&c));c=cfg();c.radius_m=NAN;assert(!Nav_ConfigValid(&c));
 c=cfg();c.flow_rx_m=c.flow_ry_m=0;Nav_Init(&s,&c);
 for(uint32_t i=0;i<6;i++){uint32_t t=0xffffffe0u+i*20u;input(&s,t,1,1,true);Nav_Step(&s,t);}
 assert(fabsf(s.out.x_m-0.1f)<0.001f && !(s.out.flags&NAV_CONTINUITY_LOST));
 /* One wheel-space residual can lie in the kinematic null space. */
 Nav_Init(&s,&c);
 for(uint32_t t=100;t<=200;t+=20){
  input(&s,t,0,0,true);unsigned k=(s.wi+NAV_HISTORY-1)%NAV_HISTORY;
  s.motions[k].wheel[0]=1;s.motions[k].wheel[1]=1;s.motions[k].wheel[2]=-1;s.motions[k].wheel[3]=-1;
  Nav_Step(&s,t);
 }
 assert(s.out.flags&NAV_SLIP);
}
static void rotation_tests(void){
 NavConfig c=cfg();NavState s;Nav_Init(&s,&c);
 for(uint32_t t=100;t<=1100;t+=20){
  float yaw=(float)(t-100)*0.001f;
  NavImu m={.sample_ms=t,.q={cosf(yaw/2),0,0,sinf(yaw/2)},.gyro_rad_s={0,0,1}};
  Nav_PushImu(&s,&m);NavWheelMotion w={.ms=t,.valid=true,.wz=1,.wheel={-.3f,.3f,-.3f,.3f}};
  s.motion=w;s.motions[s.wi]=w;s.wi=(uint8_t)((s.wi+1)%NAV_HISTORY);
  NavFlow f={.sample_ms=t,.distance_mm=200,.flow_x=-5,.flow_y=10,.tof_status=1,.flow_status=1,.quality=100};
  Nav_PushFlow(&s,&f);Nav_Step(&s,t);
 }
 assert(fabsf(s.out.yaw_rad-1)<0.002f);assert(hypotf(s.out.x_m,s.out.y_m)<0.001f);
 assert(!(s.out.flags&NAV_SLIP));
 Nav_Init(&s,&c);input(&s,100,0,0,true);
 NavImu tilt={.sample_ms=101,.q={cosf(0.15f),sinf(0.15f),0,0}};
 Nav_PushImu(&s,&tilt);Nav_Step(&s,101);assert(!(s.out.flags&NAV_POSE_VALID));
 Nav_Init(&s,&c);
 input(&s,100,1,0,true);Nav_Step(&s,100);input(&s,120,1,0,true);Nav_Step(&s,120);
 assert(!(s.out.flags&NAV_SLIP));Nav_Step(&s,500);
 input(&s,520,1,0,true);Nav_Step(&s,520);assert(!(s.out.flags&NAV_SLIP));
}
static void bus_tests(void){
 NavBusClear b;Nav_BusBegin(&b,100);Nav_BusTick(&b,100,true,true);
 assert(b.status==NAV_BUS_READY && b.pulses==0);
 Nav_BusBegin(&b,100);
 for(uint32_t t=100;t<=145 && b.status==NAV_BUS_CLEARING;t++)
  Nav_BusTick(&b,t,b.scl_release,b.sda_release&&b.pulses>=3);
 assert(b.status==NAV_BUS_READY && b.pulses<=9 && b.sda_release && b.scl_release);
 Nav_BusBegin(&b,100);
 for(uint32_t t=100;t<=140;t++)Nav_BusTick(&b,t,false,false);
 assert(b.status==NAV_BUS_STUCK && b.sda_release && b.scl_release);
 Nav_BusBegin(&b,0xfffffff0u);
 for(uint32_t i=0;i<=40;i++)Nav_BusTick(&b,0xfffffff0u+i,b.scl_release,false);
 assert(b.status==NAV_BUS_STUCK && b.pulses<=9);
}
static void imu_only_tests(void){
 NavConfig c=cfg();c.flow_enabled=false;NavState s;Nav_Init(&s,&c);
 for(uint32_t t=100;t<=1100;t+=20){
  /* Even a conflicting flow injection cannot affect this mode. */
  input(&s,t,1,-2,true);Nav_Step(&s,t);
 }
 assert(fabsf(s.out.x_m-1)<0.002f);
 assert(s.out.flags&NAV_WHEEL_IMU);
 assert(s.out.flags&NAV_POSE_VALID);
 assert(s.out.flags&NAV_SLIP_UNKNOWN);
 assert(!(s.out.flags&(NAV_FLOW_VALID|NAV_FUSED|NAV_SLIP|NAV_DEGRADED)));
 assert(s.out.flow_vx==0 && s.out.flow_vy==0);
 float x=s.out.x_m;
 input(&s,1120,0,2,true);s.motion.valid=false;Nav_Step(&s,1120);
 assert(!(s.out.flags&NAV_POSE_VALID));assert(s.out.x_m==x);
 NavConfig project=Nav_ProjectConfig();assert(!project.flow_enabled);
}
int main(void){protocol_tests();kinematics_tests();wheel_tests();fusion_tests();stream_edge_tests();gating_tests();rotation_tests();bus_tests();imu_only_tests();puts("nav: 9 groups passed, including explicitly selected IMU + wheels mode");return 0;}

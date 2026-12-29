/* EN1 drive qualification. Optional PB11 observation cannot grant motion. Foreground
 * calls mirror the original drive interlock so both profiles use the same
 * CAN stop queue, latched timeout, watchdog and close/open boundaries. */
#include "ops_port.h"
#include "can_bridge.h"
#include "uart_io.h"
#include "board_CAN2_1M_X35_ID5_X28_ID6_DM4310_MANUAL_JOG.h"
#include <stdio.h>
#include <string.h>
#if !RC_ENCODER_MANUAL || RC_OPS_INSTALLED || RC_LEGACY_IMU_ENABLED
#error "Select one drive qualification profile"
#endif

typedef struct {
 uint32_t speed_at,pos_at,status_at,anchor_at;
 int64_t anchor;
 bool speed,pos,healthy,enabled,zero,pair,anchored,still;
} WheelProof;
typedef struct {unsigned speed,pos,healthy,enabled,still;} WheelMasks;
static WheelProof proof[4];
static uint16_t generation,previous;
static uint32_t replied;
static bool granted,have_token;
#if RC_EN1_OPS
/* Only a newly opened, idle CAN session can opt into the additional
 * mandatory pose gate. Never downgrade it until CAN is closed/reopened. */
static bool bound_ops;
bool EncoderPort_BindOps(void){
 if(!CanBridge_IsOpen() || have_token || granted || CanBridge_WheelTimeoutMask())return false;
 bound_ops=true;
 return true;
}
static bool pose_ok(uint32_t now){return !bound_ops || Observer_DriveReady(now);}
#else
static bool pose_ok(uint32_t now){(void)now;return true;}
#endif

static void invalidate(void){
 if(granted){generation++;granted=false;}
 for(unsigned i=0;i<4;i++)
  proof[i].pair=proof[i].zero=proof[i].anchored=proof[i].still=false;
}
void OpsPort_NewSession(void){
#if RC_EN1_OPS
 bound_ops=false;
 Observer_NewSession();
#endif
 memset(proof,0,sizeof proof);generation++;have_token=granted=false;
}
void OpsPort_Init(void){
 OpsPort_NewSession();
#if RC_EN1_OPS
 Observer_Init();
#endif
}
bool OpsPort_Get(OpsView *v){(void)v;return false;}
static WheelMasks feedback(uint32_t now){
 WheelMasks m={0};
 for(unsigned i=0;i<4;i++){
  WheelProof *w=&proof[i];unsigned b=1u<<i;
  if(w->speed&&now-w->speed_at<240u)m.speed|=b;
  if(w->pos&&now-w->pos_at<360u)m.pos|=b;
  if(w->healthy&&now-w->status_at<1500u){
   m.healthy|=b;
   if(w->enabled)m.enabled|=b;
  }
  if(w->pair&&w->still)m.still|=b;
 }
 m.still&=m.speed&m.pos;
 return m;
}
static bool live(WheelMasks m){
 return CanBridge_IsOpen()&&!CanBridge_WheelTimeoutMask()&&
        (m.speed&m.pos&m.healthy&m.enabled)==15u;
}
bool EncoderPort_MayEnable(uint32_t now){
 WheelMasks m=feedback(now);
 return pose_ok(now)&&have_token&&now-replied<230u&&CanBridge_IsOpen()&&!CanBridge_WheelTimeoutMask()&&
        (m.speed&m.pos&m.healthy&m.still)==15u;
}
bool OpsPort_DriveReady(uint32_t now){
 if(granted&&(!pose_ok(now)||now-replied>=230u||!live(feedback(now))))invalidate();
 return granted;
}
void OpsPort_Service(void){
 if(granted)(void)OpsPort_DriveReady(HAL_GetTick());
#if RC_EN1_OPS
 Observer_Service();
#endif
}
void OpsPort_Wheel(unsigned a,unsigned rpm,uint32_t at){
#if RC_EN1_OPS
 Observer_Wheel(a,rpm,at);
#endif
 if(a<1||a>4)return;
 WheelProof *w=&proof[a-1];
 uint32_t gap=at-w->speed_at;
 if(rpm>140u){w->speed=false;invalidate();return;}
 if(w->speed&&gap>=240u)invalidate();
 w->pair=!rpm&&w->zero&&gap>=40u&&gap<180u;
 w->zero=!rpm;w->speed=true;w->speed_at=at;
 if(rpm)w->still=w->anchored=false;
}
void OpsPort_Position(unsigned a,const uint8_t p[7],uint32_t at){
#if RC_EN1_OPS
 Observer_Position(a,p,at);
#endif
 if(a<1||a>4||p[0]!=0x36||p[1]>1||p[6]!=0x6b)return;
 WheelProof *w=&proof[a-1];
 uint32_t raw=((uint32_t)p[2]<<24)|((uint32_t)p[3]<<16)|((uint32_t)p[4]<<8)|p[5];
 int64_t x=p[1]?-(int64_t)raw:(int64_t)raw;
 if(w->pos&&at-w->pos_at>=360u)invalidate();
 if(!w->anchored||x-w->anchor>48||x-w->anchor< -48){
  w->anchor=x;w->anchor_at=at;w->anchored=true;w->still=false;
 }else if(at-w->anchor_at>=80u)w->still=true;
 w->pos=true;w->pos_at=at;
}
void EncoderPort_Observe(unsigned a,const uint8_t *p,unsigned n,uint32_t at){
 if(a<1||a>4||!n||p[n-1]!=0x6b)return;
 WheelProof *w=&proof[a-1];
 if(n==4&&p[0]==0x3c){
  if(w->healthy&&at-w->status_at>=1500u)invalidate();
  w->healthy=(p[1]&63u)==3u&&!(p[2]&12u);w->enabled=(p[2]&1u)!=0;w->status_at=at;
  if(!w->healthy||(!w->enabled&&granted))invalidate();
 }else if(n==3&&(p[0]==0xf6||p[0]==0xfe||p[0]==0xf3)&&p[1]!=2){
  w->healthy=false;invalidate();
 }
}
void OpsPort_Print(void){
#if RC_EN1_OPS
 Observer_Print();
#else
 Uart1_Puts("ENC,NO_OPS\r");
#endif
}
void OpsPort_Reply(uint16_t token){
 uint32_t now=HAL_GetTick();
 bool current=OpsPort_DriveReady(now);
 WheelMasks m=feedback(now);
 bool ok=pose_ok(now)&&live(m)&&(current||m.still==15u);
 /* Unsigned half range permits wrap and lost polls, not replay. */
 uint16_t delta=(uint16_t)(token-previous);
 if(have_token&&(!delta||delta>=0x8000u))return;
 char out[64];
 int n=snprintf(out,sizeof out,"EN1,%04X,%08lX,%04X,%X,%X,%X,%X,%X,%u",
   (unsigned)token,(unsigned long)now,(unsigned)generation,m.speed,m.pos,m.healthy,m.enabled,m.still,(unsigned)ok);
 if(n<=0||(unsigned)n>sizeof out-7u)return;
 uint16_t crc=Ops_Crc16((const uint8_t*)out,(unsigned)n);
 if(snprintf(out+n,7,",%04X\r",(unsigned)crc)!=6)return;
 if(Uart1_Write(out,(uint32_t)n+6u)){
  have_token=true;previous=token;granted=ok;replied=now;
 }
}

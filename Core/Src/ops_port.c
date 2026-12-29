#include "ops_port.h"
#include "can_bridge.h"
#include "uart_io.h"
#include "board_CAN2_1M_X35_ID5_X28_ID6_DM4310_MANUAL_JOG.h"
#include <stdio.h>
/* EN1 owns the only drive gate. Compile the same PB11 acquisition path
 * in its own namespace, with no authority to grant wheel motion. */
#if RC_EN1_OPS
#define OpsPort_Init Observer_Init
#define OpsPort_NewSession Observer_NewSession
#define OpsPort_Wheel Observer_Wheel
#define OpsPort_Position Observer_Position
#define OpsPort_Service Observer_Service
#define OpsPort_Get Observer_Get
#define OpsPort_Print Observer_Print
#define OpsPort_Reply Observer_Reply
#define OpsPort_DriveReady Observer_DriveReady
#endif
#if RC_LEGACY_IMU_ENABLED || (!RC_OPS_INSTALLED && !RC_EN1_OPS)
#error "OPS owns USART3. Disable legacy nav and enable OPS."
#endif
/* Foreground only. DMA1 Stream1 ch4 (not USART2 Stream5). 2048 bytes at
   921600 8N1 last >22 ms even on a continuously busy wire. Timeout rather
   than accepting ambiguous data if service falls behind. No TX on PB10. */
#if RC_EN1_OPS
/* Mounted 50 Hz hardware. The 10 Hz OP2 build retains its original limits. */
#define POSE_MAX_AGE 80u
#define POLL_MAX_AGE 190u
#else
#define POSE_MAX_AGE 230u
#define POLL_MAX_AGE 230u
#endif
#define RING 2048u
#define D DMA1_Stream1
#define U USART3
static volatile uint8_t bytes[RING] __attribute__((aligned(4)));
static uint32_t tail,last,latest[4];
static uint8_t seen,turning,enc_seen;
static int64_t enc_anchor[4];
static uint32_t enc_at[4];
static Ops state;
static bool running;
/* Foreground-only. Never carry proof of rest from a previous CAN session. */
static bool qualified;
static uint32_t proof_at, proof_epoch;
void OpsPort_NewSession(void){
    qualified=false;
    enc_seen=seen=turning=0;
    Ops_ResetLearning(&state);
}
static bool wheels_fresh(uint32_t now){
    if(seen!=15)return false;
    for(unsigned i=0;i<4;i++)if(now-latest[i]>=240u)return false;
    return true;
}
static bool usable(uint32_t now){
    const OpsView *v=&state.view;
    return CanBridge_IsOpen() && v->live && v->calibrated &&
           now-v->at<POSE_MAX_AGE && now-state.learned_at<60000u &&
           wheels_fresh(now) && !CanBridge_WheelTimeoutMask();
}
bool OpsPort_DriveReady(uint32_t now){
    if(!qualified || proof_epoch!=state.view.epoch || now-proof_at>=POLL_MAX_AGE || !usable(now)){
        qualified=false;
        return false;
    }
    return true;
}
void OpsPort_Wheel(unsigned a,unsigned rpm,uint32_t at){
    if(a<1 || a>4)return;
    uint8_t bit=(uint8_t)(1u<<(a-1));
    latest[a-1]=at;seen|=bit;
    if(rpm){
        turning|=bit;enc_seen=0;Ops_ResetLearning(&state);
    }else turning&=(uint8_t)~bit;
}
/* 0x36 signed magnitude, 65536 counts/rev. Compare against a fixed anchor,
   not against the preceding sample: sub-RPM rolling accumulates. */
void OpsPort_Position(unsigned a,const uint8_t p[7],uint32_t at){
    if(a<1 || a>4 || p[0]!=0x36 || p[1]>1 || p[6]!=0x6b)return;
    uint32_t u=((uint32_t)p[2]<<24)|((uint32_t)p[3]<<16)|((uint32_t)p[4]<<8)|p[5];
    int64_t z=p[1]?-(int64_t)u:(int64_t)u;
    unsigned i=a-1;uint8_t bit=(uint8_t)(1u<<i);
    int64_t dx=z-enc_anchor[i];
    if((enc_seen&bit) && (at-enc_at[i]>=360u || dx>48 || dx< -48)){
        enc_seen=0;Ops_ResetLearning(&state);
    }
    if(!(enc_seen&bit))enc_anchor[i]=z;
    enc_at[i]=at;enc_seen|=bit;
}
static bool encoders_still(uint32_t now){
    if(enc_seen!=15)return false;
    for(unsigned i=0;i<4;i++)if(now-enc_at[i]>=360u)return false;
    return true;
}
static OpsQuiet rest(uint32_t now){
    if(CanBridge_WheelTimeoutMask()||CanBridge_RecentWheelMask(now))return OPS_NO;
    if(!CanBridge_IsOpen()){seen=turning=0;return OPS_IDLE;}
    if(turning || !wheels_fresh(now))return OPS_NO;
    return encoders_still(now)?OPS_ENCODERS_STILL:OPS_WHEELS_ZERO;
}
static void start(uint32_t now){
    U->CR1=0;U->CR3=0;D->CR&=~DMA_SxCR_EN;
    if(D->CR&DMA_SxCR_EN)return;
    (void)U->SR;(void)U->DR;
    DMA1->LIFCR=0xF40u;
    D->PAR=(uint32_t)(uintptr_t)&U->DR;D->M0AR=(uint32_t)(uintptr_t)bytes;D->NDTR=RING;D->FCR=0;
    D->CR=(4u<<25)|DMA_SxCR_MINC|DMA_SxCR_CIRC|DMA_SxCR_EN;
    U->BRR=(HAL_RCC_GetPCLK1Freq()+460800u)/921600u;
    U->CR2=0;U->CR3=USART_CR3_DMAR;U->CR1=USART_CR1_UE|USART_CR1_RE;
    last=now;tail=0;running=true;
}
void OpsPort_Init(void){
    Ops_Init(&state);
    OpsPort_NewSession();running=false;
    __HAL_RCC_GPIOB_CLK_ENABLE();__HAL_RCC_DMA1_CLK_ENABLE();__HAL_RCC_USART3_CLK_ENABLE();
    GPIO_InitTypeDef g={0};
    g.Pin=GPIO_PIN_11;g.Mode=GPIO_MODE_AF_PP;g.Pull=GPIO_PULLUP;
    g.Speed=GPIO_SPEED_FREQ_HIGH;g.Alternate=GPIO_AF7_USART3;
    HAL_GPIO_Init(GPIOB,&g);
    start(HAL_GetTick());
}
static uint32_t head(void){return (RING-D->NDTR)&(RING-1u);}
static void fault(uint32_t now){
    Ops_Fault(&state);running=false;start(now);
}
void OpsPort_Service(void){
    uint32_t now=HAL_GetTick();
    Ops_Tick(&state,now);
    if(!running){start(now);return;}
    if(now-last>=18u || (U->SR&15u) || (DMA1->LISR&0x340u) || !(D->CR&DMA_SxCR_EN)){
        fault(now);return;
    }
    uint32_t end=head(),length=(end-tail)&(RING-1u);
    if(!length){last=now;return;}
    uint8_t buffer[128];
    if(length>sizeof buffer){fault(now);return;}
    __DMB();
    for(unsigned i=0;i<length;i++)buffer[i]=bytes[(tail+i)&(RING-1u)];
    __DMB();
    if(HAL_GetTick()-last>=18u || (U->SR&15u)){fault(now);return;}
    tail=end;last=now;
    OpsQuiet q=rest(now);
    for(unsigned i=0;i<length;i++)Ops_Byte(&state,buffer[i],now,q);
}
bool OpsPort_Get(OpsView *v){return Ops_Pose(&state,HAL_GetTick(),v);}
static void report(bool protected_reply,uint16_t token){
    char buf[260];
    uint32_t now=HAL_GetTick();OpsView a;bool ok=Ops_Pose(&state,now,&a);
    int offset=protected_reply?snprintf(buf,sizeof buf,"OP2,%04X,",(unsigned)token):snprintf(buf,sizeof buf,"OP1,");
    if(offset<=0 || (unsigned)offset>=sizeof buf)return;
    int n=snprintf(buf+offset,sizeof buf-(unsigned)offset,"%lu,%lu,%u,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%u,%u,%u,%lu,%lu,%lu,%lu,%lu,%lu,%lu\r",
        (unsigned long)now,(unsigned long)a.at,(unsigned)a.raw.seq,
        (long)a.raw.x100,(long)a.raw.y100,(long)a.raw.yaw1000,(long)a.corrected_mdeg,
        (long)(a.bias_mdeg_s*1000.f),(long)a.raw.vx1000,(long)a.raw.vy1000,
        (long)a.raw.ax1000,(long)a.raw.ay1000,(unsigned)a.live,(unsigned)ok,(unsigned)a.learning,
        (unsigned long)a.epoch,(unsigned long)a.frames,(unsigned long)a.gaps,
        (unsigned long)a.corrupt,(unsigned long)a.reject,(unsigned long)a.stale,(unsigned long)a.io);
    if(n<=0 || (unsigned)n>=sizeof buf-(unsigned)offset)return;
    n+=offset;
    if(protected_reply){
        /* Replace CR with comma, CRC of the preceding ASCII bytes, CR. */
        --n;
        uint16_t crc=Ops_Crc16((const uint8_t *)buf,(unsigned)n);
        if(sizeof buf-(unsigned)n<7u)return;
        if(snprintf(buf+n,7,",%04X\r",(unsigned)crc)!=6)return;
        n+=6;
    }
    /* Only successfully queued OP2 telemetry can renew the local drive gate.
       P? and unrelated traffic never qualify. The PC independently validates
       each reply and stops on CRC, token or continuity failure. */
    if(Uart1_Write(buf,(uint32_t)n) && protected_reply){
        bool was_ready=OpsPort_DriveReady(now);
        qualified=ok && usable(now) && (was_ready ||
                  (a.learning==OPS_WHEELS_ZERO && rest(now)>=OPS_WHEELS_ZERO));
        if(qualified){proof_at=now;proof_epoch=a.epoch;}
    }
}
void OpsPort_Print(void){report(false,0);}
void OpsPort_Reply(uint16_t token){report(true,token);}

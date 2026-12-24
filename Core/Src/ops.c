#include "ops.h"
#include <math.h>
#include <string.h>
#include <limits.h>

#define TIMEOUT 260u
#ifndef OPS_BLOCK_MS
#define OPS_BLOCK_MS 3000u
#endif
#ifndef OPS_GAIN
#define OPS_GAIN 0.75f
#endif
#define MAX_BIAS 10.0f /* millidegrees/s. Larger trends need independent evidence. */
uint16_t Ops_Crc16(const uint8_t *p,unsigned n){
    uint16_t c=0xffff;
    while(n--){
        c^=(uint16_t)*p++<<8;
        for(int j=0;j<8;j++)c=(uint16_t)((c<<1)^((c&0x8000)?0x1021:0));
    }
    return c;
}
static int32_t s32(const uint8_t *p){
    uint32_t u=(uint32_t)p[0]|(uint32_t)p[1]<<8|(uint32_t)p[2]<<16|(uint32_t)p[3]<<24;
    int32_t a;memcpy(&a,&u,4);return a;
}
static int32_t wrap(int64_t x){
    x%=360000;
    if(x>=180000)x-=360000;
    if(x< -180000)x+=360000;
    return (int32_t)x;
}
static void end_segment(Ops *s){
    OpsView *v=&s->view;
    v->live=false;v->accepted=0;v->learning=0;v->calibrated=false;
    s->quiet=0;s->correction_mdeg=0;v->bias_mdeg_s=0;
}
void Ops_Init(Ops *s){memset(s,0,sizeof *s);}
void Ops_Fault(Ops *s){s->view.io++;s->n=0;end_segment(s);}
void Ops_Tick(Ops *s,uint32_t ms){
    OpsView *v=&s->view;
    if(v->accepted && ms-v->at>=TIMEOUT){
        v->stale++;s->n=0;end_segment(s);
    }
    if(v->calibrated && ms-s->learned_at>=60000u){
        v->calibrated=false;v->bias_mdeg_s=0;
    }
}
bool Ops_Pose(const Ops *s,uint32_t ms,OpsView *out){
    *out=s->view;
    if(ms-out->at>=TIMEOUT)out->live=false;
    if(ms-s->learned_at>=60000u)out->calibrated=false;
    return out->live && out->calibrated;
}
static void update(Ops *s,OpsRaw a,uint32_t ms,OpsQuiet rest){
    OpsView *v=&s->view;
    v->frames++;
    Ops_Tick(s,ms);
    if(v->accepted && (uint16_t)(a.seq-v->raw.seq)!=1u){
        v->gaps++;end_segment(s);
    }
    float speed2=(float)a.vx1000*a.vx1000+(float)a.vy1000*a.vy1000;
    /* Broad plausibility gates for this platform, not an accuracy claim.
       Reject integer saturation even if the checksum is correct. */
    if(speed2>3000000.f*3000000.f || fabsf((float)a.ax1000)>2.0e9f ||
       fabsf((float)a.ay1000)>2.0e9f || fabsf((float)a.x100)>1e7f ||
       fabsf((float)a.y100)>1e7f || a.yaw1000==INT_MIN || a.yaw1000==INT_MAX){
        v->reject++;end_segment(s);return;
    }
    if(!v->accepted){
        v->epoch++;
    }else{
        uint32_t dt=ms-v->at;
        int32_t dyaw=wrap((int64_t)a.yaw1000-v->raw.yaw1000);
        float dx=(float)(a.x100-v->raw.x100),dy=(float)(a.y100-v->raw.y100);
        float lim=500.f+300.f*dt;
        if(!dt || dx*dx+dy*dy>lim*lim || fabsf((float)dyaw)>500.f+410.f*dt){
            v->reject++;end_segment(s);return;
        }
        /* Predict with the previous estimate. Never pin heading, including at rest.
           Rotation during a drive is measured, not allowed into bias training. */
        if(v->calibrated)s->correction_mdeg+=v->bias_mdeg_s*(float)dt*.001f;
        if(fabsf(s->correction_mdeg)>360000.f)s->correction_mdeg-=copysignf(360000.f,s->correction_mdeg);
        bool calm=rest!=OPS_NO && speed2<=15000.f*15000.f && dx*dx+dy*dy<=36.f &&
                  fabsf((float)dyaw)<=3.f+.022f*dt;
        if(!calm || rest!=s->quiet){s->quiet=0;v->learning=0;}
        if(calm && !s->quiet){
            s->quiet=(uint8_t)rest;s->start=ms;s->block_mdeg=0;s->x0=a.x100;s->y0=a.y100;
        }else if(calm){
            uint32_t span=ms-s->start;
            s->block_mdeg+=(float)dyaw;
            float x=(float)(a.x100-s->x0),y=(float)(a.y100-s->y0);
            if(x*x+y*y>100.f || fabsf(s->block_mdeg)>5.f+.010f*span){
                s->quiet=0;v->learning=0;
            }else if(span>=OPS_BLOCK_MS){
                float z=s->block_mdeg*1000.f/(float)span;
                if(fabsf(z)<=MAX_BIAS){
                    float k=v->calibrated?OPS_GAIN:1.f;
                    v->bias_mdeg_s+=k*(z-v->bias_mdeg_s);
                    v->calibrated=true;s->learned_at=ms;v->learning=(uint8_t)rest;
                }else v->learning=0;
                s->start=ms;s->block_mdeg=0;s->x0=a.x100;s->y0=a.y100;
            }
        }
    }
    v->corrected_mdeg=wrap((int64_t)a.yaw1000-(int32_t)roundf(s->correction_mdeg));
    v->raw=a;v->at=ms;if(v->accepted<UINT32_MAX)v->accepted++;
    v->live=v->accepted>=5;
}
void Ops_Byte(Ops *s,uint8_t b,uint32_t ms,OpsQuiet rest){
    static const uint8_t prefix[]={0xaa,0x55,2,1,30};
    s->bytes[s->n++]=b;
    while(s->n){
        if(!memcmp(s->bytes,prefix,s->n<5?s->n:5)){
            if(s->n<38)return;
            uint8_t *p=s->bytes;
            if(p[37]==0xa5 && Ops_Crc16(p+2,33)==(uint16_t)(p[35]|(p[36]<<8))){
                OpsRaw a={s32(p+7),s32(p+11),s32(p+15),s32(p+19),s32(p+23),s32(p+27),s32(p+31),
                          (uint16_t)(p[5]|(p[6]<<8))};
                s->n=0;update(s,a,ms,rest);return;
            }
            s->view.corrupt++;end_segment(s);
        }
        s->n--;memmove(s->bytes,s->bytes+1,s->n);
    }
}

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
#define MAX_BIAS 10.0f /* mdeg/s at ordinary rest */
#define COLD_LIMIT 90.0f /* Requires four independent, stationary encoder streams. */
#define COLD_WINDOWS 5u
#define COLD_WINDOW_MS 3000u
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
void Ops_ResetLearning(Ops *s){
    s->quiet=0;s->view.learning=0;s->cold.active=false;s->noise.head=s->noise.count=0;s->noise.one_frame=false;
}
static void end_segment(Ops *s){
    OpsView *v=&s->view;
    v->live=false;v->accepted=0;v->learning=0;v->calibrated=false;
    Ops_ResetLearning(s);s->elevated=false;s->correction_mdeg=0;v->bias_mdeg_s=0;
}
void Ops_Init(Ops *s){memset(s,0,sizeof *s);}
void Ops_Fault(Ops *s){s->view.io++;s->n=0;end_segment(s);}
void Ops_Tick(Ops *s,uint32_t ms){
    OpsView *v=&s->view;
    if(v->accepted && ms-v->at>=TIMEOUT){
        v->stale++;s->n=0;end_segment(s);
    }
    if(v->calibrated && ms-s->learned_at>=60000u){
        v->calibrated=false;v->bias_mdeg_s=0;s->elevated=false;Ops_ResetLearning(s);
    }
}
bool Ops_Pose(const Ops *s,uint32_t ms,OpsView *out){
    *out=s->view;
    if(ms-out->at>=TIMEOUT)out->live=false;
    if(ms-s->learned_at>=60000u)out->calibrated=false;
    return out->live && out->calibrated;
}
/* A high startup trend must repeat in five independent intervals. Use the
   sensor's unwrapped increments and measured times. Never step the output at
   acquisition. In particular, speed rounded to 0 RPM is insufficient proof. */
static bool cold_bias(Ops *s,const OpsRaw *a,uint32_t ms,int32_t dyaw){
    if(!s->cold.active){
        s->cold.active=true;s->cold.start=s->cold.block=ms;
        s->cold.x=a->x100;s->cold.y=a->y100;s->cold.count=0;
        s->cold.total=s->cold.part=0;
        return false;
    }
    float x=(float)(a->x100-s->cold.x),y=(float)(a->y100-s->cold.y);
    if(x*x+y*y>100.f){s->cold.active=false;return false;}
    s->cold.total+=dyaw;s->cold.part+=dyaw;
    uint32_t elapsed=ms-s->cold.block;
    if(elapsed<COLD_WINDOW_MS)return false;
    float z=(float)s->cold.part*1000.f/(float)elapsed;
    if(!s->cold.count)s->cold.low=s->cold.high=z;
    if(z<s->cold.low)s->cold.low=z;
    if(z>s->cold.high)s->cold.high=z;
    if(fabsf(z)>COLD_LIMIT || s->cold.high-s->cold.low>6.f){
        s->cold.active=false;return false;
    }
    s->cold.block=ms;s->cold.part=0;
    if(++s->cold.count<COLD_WINDOWS)return false;
    float mean=(float)s->cold.total*1000.f/(float)(ms-s->cold.start);
    s->cold.active=false;
    if(fabsf(mean)<=MAX_BIAS || fabsf(mean)>COLD_LIMIT)return false;
    s->view.bias_mdeg_s=mean;s->view.calibrated=true;s->elevated=true;
    s->learned_at=ms;s->quiet=0;
    return true;
}
/* Some stopped modules report alternating +/- one-count velocity impulses
   while accumulated position is stable. Qualify the small-bias branch only.
   Never make a high instantaneous speed a start proof. Nothing is edited in
   raw telemetry. Proof disappears on the first lost wheel/position sample. */
static void check_noise(Ops *s,const OpsRaw *a,uint32_t ms,uint32_t dt,int32_t yaw,
                        float distance2,float speed2,bool strong){
    OpsView *v=&s->view;
    if(!strong || s->elevated || dt<65u || dt>135u || distance2>25.f ||
       speed2>40000.f*40000.f || fabsf((float)yaw)>3.f+.022f*dt){
        s->noise.head=s->noise.count=0;
        return;
    }
    const unsigned n=sizeof s->noise.sample/sizeof s->noise.sample[0];
    unsigned i=s->noise.head;
    s->noise.sample[i].x=a->x100;s->noise.sample[i].y=a->y100;
    s->noise.sample[i].vx=a->vx1000;s->noise.sample[i].vy=a->vy1000;
    s->noise.sample[i].yaw=(int16_t)yaw;s->noise.sample[i].dt=(uint16_t)dt;
    s->noise.head=(uint8_t)((i+1)%n);
    if(s->noise.count<n)s->noise.count++;
    if(s->noise.count<n || speed2>15000.f*15000.f)return;
    int32_t xl=a->x100,xh=xl,yl=a->y100,yh=yl;
    int32_t vx=0,vy=0,total=0,half=0;
    float magnitude=0.f;
    unsigned span=0,mid=0,high=0,consecutive=0;
    for(unsigned j=0;j<n;j++){
        unsigned k=(s->noise.head+j)%n;
        int32_t x=s->noise.sample[k].x,y=s->noise.sample[k].y;
        int32_t u=s->noise.sample[k].vx,w=s->noise.sample[k].vy;
        if(x<xl)xl=x;
        if(x>xh)xh=x;
        if(y<yl)yl=y;
        if(y>yh)yh=y;
        if((float)u*u+(float)w*w>15000.f*15000.f){
            high++;if(++consecutive>=3)return;
        }else consecutive=0;
        vx+=u;vy+=w;magnitude+=fabsf((float)u)+fabsf((float)w);
        total+=s->noise.sample[k].yaw;span+=s->noise.sample[k].dt;
        if(j==n/2){half=total;mid=span;}
    }
    float dx=(float)(xh-xl),dy=(float)(yh-yl);
    if(!high || high>9 || span<4000u || dx*dx+dy*dy>100.f ||
       fabsf((float)vx)+fabsf((float)vy)>.40f*magnitude ||
       (float)vx*vx+(float)vy*vy>4500.f*4500.f*n*n)return;
    float z=1000.f*total/span;
    if(fabsf(z)>MAX_BIAS ||
       fabsf(1000.f*half/mid-1000.f*(total-half)/(span-mid))>7.f)return;
    if(!v->calibrated || ms-s->learned_at>=OPS_BLOCK_MS){
        v->bias_mdeg_s+= (v->calibrated?OPS_GAIN:1.f)*(z-v->bias_mdeg_s);
        v->calibrated=true;s->learned_at=ms;s->cold.active=false;
    }
    if(v->learning!=OPS_WHEELS_ZERO){
        s->noise.one_frame=true;
        v->learning=OPS_WHEELS_ZERO;
    }
}
static bool training_period(uint32_t dt){
#if RC_EN1_OPS
    return dt>=16u && dt<=24u;
#else
    return dt>=65u && dt<=135u;
#endif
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
#if RC_EN1_OPS
        /* Do not silently interpret a rate change as ordinary decimation. */
        if(!training_period(dt)){v->reject++;end_segment(s);return;}
#endif
        if(!dt || dx*dx+dy*dy>lim*lim || fabsf((float)dyaw)>500.f+410.f*dt){
            v->reject++;end_segment(s);return;
        }
        /* Predict with the previous estimate. Never pin heading, including at rest.
           Rotation during a drive is measured, not allowed into bias training. */
        if(v->calibrated)s->correction_mdeg+=v->bias_mdeg_s*(float)dt*.001f;
        if(fabsf(s->correction_mdeg)>360000.f)s->correction_mdeg-=copysignf(360000.f,s->correction_mdeg);
        if(s->noise.one_frame){v->learning=0;s->noise.one_frame=false;}
        bool strong=rest==OPS_ENCODERS_STILL;
        if(strong)rest=OPS_WHEELS_ZERO; /* OP2 wire values stay 0/1/2. */
        bool still=rest!=OPS_NO && speed2<=15000.f*15000.f && dx*dx+dy*dy<=36.f;
        bool acquired=false;
        if(!v->calibrated && strong && still && training_period(dt) &&
           fabsf((float)dyaw)<=3.f+.090f*dt){
            acquired=cold_bias(s,&a,ms,dyaw);
        }else s->cold.active=false;
        /* Track residual drift only with the same proof used for acquisition.
           Keep ordinary idle learning on its original absolute limits. */
        float predicted=s->elevated?v->bias_mdeg_s*.001f:0.f;
        bool calm=still && (!s->elevated || (strong && training_period(dt))) &&
                  fabsf((float)dyaw-predicted*dt)<=3.f+.022f*dt;
        if(!calm || rest!=s->quiet){s->quiet=0;v->learning=0;}
        if(acquired && calm)v->learning=OPS_WHEELS_ZERO;
        if(calm && !s->quiet){
            s->quiet=(uint8_t)rest;s->start=ms;s->block_mdeg=0;s->x0=a.x100;s->y0=a.y100;
        }else if(calm){
            uint32_t span=ms-s->start;
            s->block_mdeg+=(float)dyaw;
            float x=(float)(a.x100-s->x0),y=(float)(a.y100-s->y0);
            if(x*x+y*y>100.f || fabsf(s->block_mdeg-predicted*span)>5.f+.010f*span){
                s->quiet=0;v->learning=0;
            }else if(span>=OPS_BLOCK_MS){
                float z=s->block_mdeg*1000.f/(float)span;
                if(fabsf(z)<=(s->elevated?COLD_LIMIT:MAX_BIAS) &&
                   (!s->elevated || fabsf(z-v->bias_mdeg_s)<=MAX_BIAS)){
                    float k=s->elevated?.4f:(v->calibrated?OPS_GAIN:1.f);
                    s->cold.active=false;
                    v->bias_mdeg_s+=k*(z-v->bias_mdeg_s);
                    v->calibrated=true;s->learned_at=ms;v->learning=(uint8_t)rest;
                }else v->learning=0;
                s->start=ms;s->block_mdeg=0;s->x0=a.x100;s->y0=a.y100;
            }
        }
        check_noise(s,&a,ms,dt,dyaw,dx*dx+dy*dy,speed2,strong);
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

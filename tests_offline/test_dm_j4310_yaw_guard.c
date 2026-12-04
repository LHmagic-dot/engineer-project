#include "dm_j4310_yaw_guard.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static unsigned checks, failures;
#define CHECK(x) do { ++checks; if (!(x)) { ++failures; \
    printf("FAIL line %d: %s\n", __LINE__, #x); } } while (0)
static void test_pack(void)
{
    DM_Frame f = {0};
    DM_Limits l = {12.5f, 30, 10};
    CHECK(DM_PackMIT(1, l, 0, .2f, 0, .5f, 0, &f));
    CHECK(f.id == 1 && f.len == 8);
    CHECK((((f.data[3] & 15U) << 8) | f.data[4]) == 0);
    static const uint8_t expected[8] = {0x80,0,0x80,0xd0,0,0x19,0xa8,0};
    CHECK(memcmp(f.data, expected, 8) == 0);
    CHECK(!DM_PackMIT(16,l,0,0,0,.5f,0,&f));
    CHECK(!DM_PackMIT(1,l,0,NAN,0,.5f,0,&f));
    CHECK(!DM_PackMIT(1,l,0,31,0,.5f,0,&f));
    CHECK(!DM_PackMIT(1,l,0,0,501,.5f,0,&f));
    CHECK(!DM_PackMIT(1,l,0,0,0,6,0,&f));
    CHECK(!DM_PackMIT(1,l,0,0,0,.5f,11,&f));
    CHECK(!DM_PackMIT(1,(DM_Limits){0,30,10},0,0,0,.5f,0,&f));
    CHECK(DM_PackMIT(1,l,-12.5f,-30,0,0,-10,&f));
    CHECK(f.data[0]==0 && f.data[1]==0 && f.data[2]==0 && f.data[7]==0);
    CHECK(DM_PackMIT(1,l,12.5f,30,500,5,10,&f));
    for (unsigned i=0;i<8;++i) CHECK(f.data[i]==255);
}

static uint32_t fbits(float v) { uint32_t u; memcpy(&u,&v,4); return u; }
static float as_float(uint32_t u) { float v; memcpy(&v,&u,4); return v; }
static uint32_t le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1]<<8) | ((uint32_t)p[2]<<16) | ((uint32_t)p[3]<<24);
}
static unsigned encoded(float v,float max,unsigned bits)
{
    return (unsigned)lroundf((v+max)*(float)((1U<<bits)-1)/(2*max));
}
static DM_Frame feedback(DM_Controller *m,float p,float v,uint8_t status,uint8_t temp)
{
    unsigned pi=encoded(p,m->limits.pmax,16), vi=encoded(v,m->limits.vmax,12);
    unsigned ti=encoded(0,m->limits.tmax,12);
    DM_Frame f={.id=m->config.master_id,.len=8};
    f.data[0]=(uint8_t)((status<<4)|m->config.motor_id);
    f.data[1]=(uint8_t)(pi>>8); f.data[2]=(uint8_t)pi;
    f.data[3]=(uint8_t)(vi>>4); f.data[4]=(uint8_t)((vi<<4)|(ti>>8));
    f.data[5]=(uint8_t)ti; f.data[6]=temp; f.data[7]=temp;
    return f;
}
static void test_feedback_profile(void)
{
    DM_Controller m={.config={.motor_id=1,.master_id=0},.limits={12.5f,30,10}};
    DM_Frame f=feedback(&m,.4f,-.2f,1,32);
    DM_Feedback out;
    CHECK(DM_DecodeFeedback(&f,1,0,m.limits,&out));
    CHECK(fabsf(out.position-.4f)<.001f && fabsf(out.velocity+.2f)<.008f);
    CHECK(out.status==1 && out.mos_c==32 && out.rotor_c==32);
    f.id=3; CHECK(!DM_DecodeFeedback(&f,1,0,m.limits,&out));
    f.id=0; f.len=4; CHECK(!DM_DecodeFeedback(&f,1,0,m.limits,&out));
    f.len=8; f.data[0]=2; CHECK(!DM_DecodeFeedback(&f,1,0,m.limits,&out));
    CHECK(DM_Smooth(-1)==0 && DM_Smooth(2)==1);
    CHECK(fabsf(DM_Smooth(.5f)-.5f)<1e-6f);
    CHECK(DM_ProfileVelocity(0,.2f)==0);
    CHECK(fabsf(DM_ProfileVelocity(1000,.2f)-.1f)<1e-6f);
    CHECK(DM_ProfileVelocity(2000,.2f)==.2f);
    CHECK(fabsf(DM_ProfileVelocity(8000,.2f)-.1f)<1e-6f);
    CHECK(DM_ProfileVelocity(9000,.2f)==0);
    float previous=0;
    for(unsigned t=0;t<=2000;t+=10) {
        float current=DM_ProfileVelocity(t,.2f);
        CHECK(current>=previous-1e-6f && current<=.200001f);
        CHECK(current-previous<=.002f);
        previous=current;
    }
    CHECK(DM_ProfileVelocity(1000,-.2f)<0);
}

typedef struct {
    DM_Frame queue[4096];
    unsigned head,tail,enables,disables,writes,controls;
    bool fail,drop_parameters,drop_feedback,drop_prime_feedback,enabled;
    uint32_t mode,timeout;
    float gr,bus,uv,oc,pmax,vmax,tmax,position,max_v,friction;
} Mock;
static bool mock_send(void *user,const DM_Frame *f)
{
    Mock *b=user;
    if(b->fail || b->tail>=4096) return false;
    b->queue[b->tail++]=*f;
    return true;
}
static void setup(DM_Controller *m,Mock *b)
{
    memset(b,0,sizeof(*b));
    b->mode=1; b->gr=10; b->bus=24; b->uv=15; b->oc=.8f;
    b->pmax=12.5f; b->vmax=30; b->tmax=10;
    b->friction=.3f; /* Hardware stayed still at Kd*v = 0.1 N*m (2026-11-12). */
    DM_Init(m,(DM_Config){1,0,.2f,10,.5f,.1f,false},mock_send,b);
}
static bool is_special(const DM_Frame *f)
{
    for(unsigned i=0;i<7;++i) if(f->data[i]!=255) return false;
    return f->len==8;
}
static void pump(DM_Controller *m,Mock *b,uint32_t now)
{
    while(b->head<b->tail) {
        DM_Frame f=b->queue[b->head++];
        if(f.id==0x7ff) {
            CHECK(f.data[2]==0x33 || f.data[2]==0x55);
            uint32_t value=0;
            if(f.data[2]==0x55) {
                ++b->writes;
                CHECK(!b->enabled);
                CHECK(f.data[3]==3 || f.data[3]==9 || f.data[3]==0x16);
                if(f.data[3]==3) b->oc=as_float(le32(f.data+4));
                if(f.data[3]==9) b->timeout=le32(f.data+4);
                if(f.data[3]==0x16) b->vmax=as_float(le32(f.data+4));
            }
            switch(f.data[3]) {
            case 0x0a: value=b->mode; break;
            case 0x14: value=fbits(b->gr); break;
            case 0x3c: value=fbits(b->bus); break;
            case 0x00: value=fbits(b->uv); break;
            case 0x15: value=fbits(b->pmax); break;
            case 0x16: value=fbits(b->vmax); break;
            case 0x17: value=fbits(b->tmax); break;
            case 3: value=fbits(b->oc); break;
            case 9: value=b->timeout; break;
            default: CHECK(false); break;
            }
            if(b->drop_parameters) continue;
            DM_Frame r=f; r.id=m->config.master_id; r.len=8;
            for(unsigned i=0;i<4;++i) r.data[4+i]=(uint8_t)(value>>(8*i));
            DM_OnFrame(m,&r,now);
        } else {
            float velocity=0;
            CHECK(f.id==m->config.motor_id && f.len==8);
            if(is_special(&f)) {
                CHECK(f.data[7]==0xfc || f.data[7]==0xfd);
                if(f.data[7]==0xfc) {
                    ++b->enables; b->enabled=true;
                    CHECK(b->mode==1 && b->timeout==2000 && b->oc<=.100001f && b->vmax==1);
                } else {++b->disables; b->enabled=false;}
            } else {
                ++b->controls;
                unsigned praw=((unsigned)f.data[0]<<8)|f.data[1];
                unsigned vraw=((unsigned)f.data[2]<<4)|(f.data[3]>>4);
                unsigned kpraw=((f.data[3]&15U)<<8)|f.data[4];
                unsigned kdraw=((unsigned)f.data[5]<<4)|(f.data[6]>>4);
                float pdes=(float)praw*2*b->pmax/65535-b->pmax;
                float vdes=(float)vraw*2*b->vmax/4095-b->vmax;
                float kp=(float)kpraw*500/4095, kd=(float)kdraw*5/4095;
                unsigned traw=((f.data[6]&15U)<<8)|f.data[7];float tff=(float)traw*2*b->tmax/4095-b->tmax;
                CHECK(fabsf(tff)<.083f);
                /* Before enable, a Kp command may only hold the current shaft angle. */
                CHECK(b->enabled || kpraw==0 || fabsf(pdes-b->position)<.01f);
                CHECK(fabsf(vdes)<=.21f);
                if(fabsf(vdes)>b->max_v) b->max_v=fabsf(vdes);
                if(b->enabled) {
                    /* Coulomb friction: the shaft sticks until MIT torque exceeds it. */
                    float tau=kp*(pdes-b->position)+kd*vdes+tff;
                    if(fabsf(tau)>b->friction)
                        velocity=(tau-copysignf(b->friction,tau))/(kp*.01f+kd);
                    b->position+=velocity*.01f;
                }
            }
            if(!b->drop_feedback && m->limits.tmax>0 &&
                !(b->drop_prime_feedback && !b->enabled && !is_special(&f))) {
                DM_Frame r=feedback(m,b->position,velocity,b->enabled?1:0,30);
                DM_OnFrame(m,&r,now);
            }
        }
    }
}
static uint32_t run_to_running(DM_Controller *m,Mock *b)
{
    CHECK(DM_Arm(m)); CHECK(DM_Start(m,100));
    uint32_t now=100;
    for(;now<500 && m->state!=DM_RUNNING && m->state!=DM_FAULT;now+=10) {
        DM_Poll(m,now); pump(m,b,now);
    }
    CHECK(m->state==DM_RUNNING);
    return now;
}
static void test_full_run(void)
{
    DM_Controller m; Mock b; setup(&m,&b);
    for(unsigned t=0;t<50;++t) DM_Poll(&m,t);
    CHECK(b.tail==0 && !DM_Start(&m,100));
    uint32_t now=run_to_running(&m,&b);
    CHECK(b.writes==3 && b.enables==1);
    for(;now<10500 && m.state!=DM_DONE && m.state!=DM_FAULT;now+=10) {
        DM_Poll(&m,now); pump(&m,&b,now);
    }
    CHECK(m.state==DM_DONE && m.fault==DM_OK);
    CHECK(b.max_v>.18f && b.position>1.2f && b.position<1.6f);
    CHECK(!b.enabled && !m.armed && b.disables>=2);
    CHECK(!DM_Start(&m,now));
    unsigned count=b.tail; DM_Poll(&m,now+500); CHECK(b.tail==count);
    CHECK(DM_Reset(&m) && m.state==DM_IDLE && !m.armed);
}
static void test_preflight_failures(void)
{
    DM_Controller m; Mock b;
    for(unsigned scenario=0;scenario<6;++scenario) {
        setup(&m,&b);
        if(scenario==0) b.mode=3;
        if(scenario==1) b.gr=1;
        if(scenario==2) b.bus=29;
        if(scenario==3) b.vmax=0;
        if(scenario==4) b.pmax=NAN;
        if(scenario==5) b.tmax=0;
        CHECK(DM_Arm(&m) && DM_Start(&m,100));
        for(uint32_t t=100;t<600 && m.state!=DM_FAULT;t+=10) {DM_Poll(&m,t);pump(&m,&b,t);}
        CHECK(m.state==DM_FAULT && m.fault==DM_BAD_PARAMETER && b.enables==0);
    }
    setup(&m,&b); b.drop_parameters=true;
    CHECK(DM_Arm(&m) && DM_Start(&m,100));
    for(uint32_t t=100;t<=270;t+=10) {DM_Poll(&m,t);pump(&m,&b,t);}
    CHECK(m.fault==DM_PARAMETER_TIMEOUT && b.enables==0);
    setup(&m,&b); m.config.kd=NAN; CHECK(!DM_Arm(&m));
    setup(&m,&b); m.config.kp=25; CHECK(!DM_Arm(&m));
    setup(&m,&b); m.config.current_fraction=.2f; CHECK(!DM_Arm(&m));
    setup(&m,&b); m.config.master_id=1; CHECK(!DM_Arm(&m));
}
static void test_safety_faults(void)
{
    DM_Controller m; Mock b;
    for(unsigned scenario=0;scenario<7;++scenario) {
        setup(&m,&b); uint32_t now=run_to_running(&m,&b);
        DM_Frame f=feedback(&m,0,0,1,30);
        DM_Fault expected=DM_OK;
        if(scenario==0) {f=feedback(&m,0,.9f,1,30);expected=DM_TOO_FAST;}
        if(scenario==1) {f=feedback(&m,0,0,1,65);expected=DM_TOO_HOT;}
        if(scenario==2) {f=feedback(&m,0,0,0xb,30);expected=DM_MOTOR_ERROR;}
        if(scenario==3) {f=feedback(&m,.5f,0,1,30);expected=DM_SENSOR_JUMP;}
        if(scenario==4) {m.travel=1.99f;f=feedback(&m,.1f,0,1,30);expected=DM_TOO_FAR;}
        if(scenario==5) {b.fail=true;expected=DM_TX_ERROR;}
        if(scenario==6) {DM_Emergency(&m,DM_EMERGENCY,now);expected=DM_EMERGENCY;}
        if(scenario<5) DM_OnFrame(&m,&f,now);
        else if(scenario==5) DM_Poll(&m,now+10);
        CHECK(m.state==DM_FAULT && m.fault==expected);
        CHECK(!DM_Arm(&m) && !DM_Start(&m,now));
        CHECK(!DM_Reset(&m));
    }
    setup(&m,&b); uint32_t now=run_to_running(&m,&b); b.drop_feedback=true;
    for(uint32_t t=now;t<now+120;t+=10) {DM_Poll(&m,t);pump(&m,&b,t);}
    CHECK(m.fault==DM_NO_FEEDBACK);
    setup(&m,&b); now=run_to_running(&m,&b);
    DM_Poll(&m,now+31); CHECK(m.fault==DM_LOOP_LATE);
    /* Stalled shaft: the position target runs away, so torque must not keep rising. */
    setup(&m,&b); b.friction=100; now=run_to_running(&m,&b);
    for(;now<10500 && m.state!=DM_FAULT;now+=10) {DM_Poll(&m,now);pump(&m,&b,now);}
    CHECK(m.state==DM_FAULT && m.fault==DM_TRACKING && b.enables==1);
    for(uint32_t t=now;t<now+300;t+=10) {DM_Poll(&m,t);pump(&m,&b,t);}
    CHECK(!b.enabled);
    /* Reported torque far above what the tracking guard permits is abnormal. */
    setup(&m,&b); now=run_to_running(&m,&b);
    DM_Frame strong=feedback(&m,0,0,1,30);
    unsigned ti=encoded(2.0f,m.limits.tmax,12);
    strong.data[4]=(uint8_t)((strong.data[4]&0xf0U)|(ti>>8)); strong.data[5]=(uint8_t)ti;
    DM_OnFrame(&m,&strong,now);
    CHECK(m.state==DM_FAULT && m.fault==DM_OVER_TORQUE);
    /* Position is mapped to +/-PMAX; refuse a run whose travel could cross it. */
    setup(&m,&b); b.position=11;
    CHECK(DM_Arm(&m) && DM_Start(&m,100));
    for(uint32_t t=100;t<600 && m.state!=DM_FAULT;t+=10) {DM_Poll(&m,t);pump(&m,&b,t);}
    CHECK(m.state==DM_FAULT && m.fault==DM_BAD_PARAMETER && b.enables==0);
}
static void test_stop_and_tick_wrap(void)
{
    DM_Controller m; Mock b; setup(&m,&b);
    uint32_t now=run_to_running(&m,&b);
    for(unsigned i=0;i<300;++i,now+=10) {DM_Poll(&m,now);pump(&m,&b,now);}
    DM_Stop(&m,now); CHECK(m.state==DM_STOPPING);
    uint32_t stop_at=m.state_at;
    DM_Stop(&m,now+10); CHECK(m.state_at==stop_at);
    float previous=m.command_velocity;
    for(unsigned i=0;i<160 && m.state!=DM_DONE && m.state!=DM_FAULT;++i,now+=10) {
        DM_Poll(&m,now);pump(&m,&b,now);
        CHECK(m.command_velocity<=previous+1e-5f); previous=m.command_velocity;
    }
    CHECK(m.state==DM_DONE && !b.enabled);
    setup(&m,&b);
    now=UINT32_MAX-100;
    CHECK(DM_Arm(&m) && DM_Start(&m,now));
    for(unsigned i=0;i<970 && m.state!=DM_DONE && m.state!=DM_FAULT;++i,now+=10) {
        DM_Poll(&m,now);pump(&m,&b,now);
    }
    CHECK(m.state==DM_DONE && m.fault==DM_OK);
}
static void test_receive_deadline_and_existing_limit(void)
{
    DM_Controller m; Mock b; setup(&m,&b);
    uint32_t now=run_to_running(&m,&b);
    DM_Frame f=feedback(&m,0,0,1,30);
    DM_OnFrame(&m,&f,now+40);
    CHECK(m.state==DM_FAULT && m.fault==DM_LOOP_LATE);

    setup(&m,&b); now=run_to_running(&m,&b);
    uint32_t deadline=m.last_rx+DM_FEEDBACK_MS;
    while(now<deadline) {DM_Poll(&m,now);now+=10;}
    f=feedback(&m,0,0,1,30);
    DM_OnFrame(&m,&f,deadline);
    CHECK(m.state==DM_FAULT && m.fault==DM_NO_FEEDBACK);

    setup(&m,&b); b.oc=.05f;
    (void)run_to_running(&m,&b);
    CHECK(b.oc<=.050001f);
    setup(&m,&b); b.enabled=true;
    (void)run_to_running(&m,&b);
    CHECK(b.disables>=1);
    setup(&m,&b); b.drop_prime_feedback=true;
    CHECK(DM_Arm(&m) && DM_Start(&m,100));
    for(uint32_t t=100;t<600 && m.state!=DM_FAULT;t+=10) {DM_Poll(&m,t);pump(&m,&b,t);}
    CHECK(b.enables==0 && m.state==DM_FAULT && m.fault==DM_NO_FEEDBACK);
}
static void test_manual_precheck_run_and_release(void)
{
    DM_Controller m;Mock b;setup(&m,&b);
    CHECK(DM_ManualJog(&m,.025f,100));
    uint32_t t=100;bool running=false;
    for(;t<1500&&m.state!=DM_FAULT;t+=10){
        if(t%40==20)CHECK(DM_ManualJog(&m,.025f,t));
        DM_Poll(&m,t);pump(&m,&b,t);
        if(m.state==DM_RUNNING){running=true;CHECK(m.command_velocity<=.02501f);}
    }
    CHECK(running&&b.enables==1&&m.state==DM_RUNNING);
    CHECK(m.target_position>0);CHECK(DM_ManualJog(&m,0,t));
    CHECK(!DM_ManualJog(&m,.025f,t+1)); /* cannot restart during controlled stop */
    for(;t<4000&&m.state!=DM_DONE&&m.state!=DM_FAULT;t+=10){DM_Poll(&m,t);pump(&m,&b,t);}
    CHECK(m.state==DM_DONE&&m.fault==DM_OK&&!b.enabled);
    setup(&m,&b);CHECK(DM_ManualJog(&m,-.025f,100));
    for(t=100;t<700&&m.state!=DM_FAULT;t+=10){
        if(t%40==20)CHECK(DM_ManualJog(&m,-.025f,t));
        DM_Poll(&m,t);pump(&m,&b,t);
    }
    CHECK(m.state==DM_RUNNING&&m.command_velocity<0);
    for(;t<3000&&m.state!=DM_DONE&&m.state!=DM_FAULT;t+=10){DM_Poll(&m,t);pump(&m,&b,t);}
    CHECK(m.state==DM_DONE&&!b.enabled); /* lost operator refresh stops the axis */
}
static void test_supply_against_motor_protection(void)
{
    DM_Controller m;Mock b;setup(&m,&b);b.bus=19;m.config.supply_24v_verified=true;
    (void)run_to_running(&m,&b);CHECK(m.state==DM_RUNNING);
    CHECK(m.supply_uv==15&&m.supply_voltage==19);
    for(unsigned scenario=0;scenario<5;scenario++){
        setup(&m,&b);b.bus=19;m.config.supply_24v_verified=scenario!=4;
        if(scenario==0)b.uv=20; /* Higher-voltage protection must remain authoritative. */
        if(scenario==1)b.bus=15.9f; /* 24V manual says >=15V; keep >=1V margin. */
        if(scenario==2)b.uv=NAN;
        if(scenario==3)b.uv=0;
        CHECK(DM_Arm(&m)&&DM_Start(&m,100));
        for(uint32_t t=100;t<600&&m.state!=DM_FAULT;t+=10){DM_Poll(&m,t);pump(&m,&b,t);}
        CHECK(m.state==DM_FAULT&&m.fault==DM_BAD_PARAMETER&&b.enables==0);
    }
}
static void test_parameter_reply_is_not_motion_feedback(void)
{
    DM_Controller m;Mock b;setup(&m,&b);uint32_t now=run_to_running(&m,&b);
    DM_Feedback before=m.feedback;uint32_t last_rx=m.last_rx;
    DM_Frame query={.id=0,.len=8,.data={1,0,0x33,0x0a,1,0,0,0}};
    DM_OnFrame(&m,&query,now+1);
    CHECK(m.state==DM_RUNNING&&m.fault==DM_OK);
    CHECK(m.last_rx==last_rx&&memcmp(&before,&m.feedback,sizeof before)==0);
    m.state=DM_DONE;query.data[2]=0x55;DM_OnFrame(&m,&query,now+2);
    CHECK(m.state==DM_DONE&&m.last_rx==last_rx&&memcmp(&before,&m.feedback,sizeof before)==0);
    /* Disabled feedback can share opcode-shaped position bytes near -PMAX. */
    for(unsigned position_raw=0x33;position_raw<=0x55;position_raw+=0x22){
        m.state=DM_WAIT_OFF;m.state_at=m.last_poll=now+3;
        float position=(float)position_raw*25.0f/65535.0f-12.5f;
        DM_Frame stopped=feedback(&m,position,0,0,30);
        CHECK(stopped.data[1]==0&&stopped.data[2]==position_raw&&stopped.data[3]==0x80);
        DM_OnFrame(&m,&stopped,now+3);
        CHECK(m.state==DM_DONE&&m.last_rx==now+3);
    }

}
static void test_continuous_manual_bounds(void)
{
    DM_Controller m;Mock b;setup(&m,&b);
    CHECK(DM_ManualJog(&m,.2f,100));
    for(uint32_t t=100;t<13500&&m.state!=DM_FAULT;t+=10){
        if(t%40==20)CHECK(DM_ManualJog(&m,.2f,t));
        DM_Poll(&m,t);pump(&m,&b,t);b.head=b.tail=0;
    }
    CHECK(m.state==DM_RUNNING&&m.travel>2.0f);
    for(unsigned side=0;side<2;side++){
        setup(&m,&b);b.position=side?-11.95f:11.95f;float v=side?-.1f:.1f;
        CHECK(DM_ManualJog(&m,v,100));
        for(uint32_t t=100;t<4000&&m.state!=DM_FAULT&&m.state!=DM_DONE;t+=10){
            if(t%40==20&&m.state<=DM_RUNNING)CHECK(DM_ManualJog(&m,v,t));
            DM_Poll(&m,t);pump(&m,&b,t);b.head=b.tail=0;
            CHECK(fabsf(m.target_position)<m.limits.pmax || m.state<DM_RUNNING);
        }
        CHECK(m.state==DM_DONE&&fabsf(b.position)<12.1f);
        /* From the margin, an explicit new inward command can retreat. */
        CHECK(DM_ManualJog(&m,-v,4100));
        for(uint32_t t=4100;t<5000&&m.state!=DM_FAULT;t+=10){
            if(t%40==20)CHECK(DM_ManualJog(&m,-v,t));
            DM_Poll(&m,t);pump(&m,&b,t);b.head=b.tail=0;
        }
        CHECK(m.state==DM_RUNNING);
    }
}
static void test_cancel_slow_precheck(void)
{
 for(unsigned when=0;when<2;when++){
  DM_Controller m;Mock b;setup(&m,&b);CHECK(DM_ManualJog(&m,.001f,100));
  bool cancelled=false;
  for(uint32_t t=100;t<3000&&m.state!=DM_DONE&&m.state!=DM_FAULT;t+=10){
   if(!cancelled&&((when==0&&t>=500)||(when==1&&m.step>=10))){
    CHECK(DM_CancelManual(&m,t));cancelled=true;
   }
   if(!cancelled&&t%40==20)CHECK(DM_ManualJog(&m,.001f,t));
   DM_Poll(&m,t);
   if((t-100)%140==0)pump(&m,&b,t);
  }
  CHECK(cancelled&&m.state==DM_DONE&&m.fault==DM_OK&&!b.enabled&&b.enables==0);
  CHECK(m.manual_cancel);unsigned enables=b.enables;
  DM_Poll(&m,3100);CHECK(b.enables==enables);
 }
}
int main(void)
{
    DM_Controller manual;Mock bus;setup(&manual,&bus);
    CHECK(DM_ManualJog(&manual,0.1f,100));
    CHECK(manual.manual && manual.state==DM_PRECHECK);
    DM_Poll(&manual,250);
    CHECK(manual.state==DM_FAULT && manual.command_velocity==0);
    setup(&manual,&bus);
    CHECK(!DM_ManualJog(&manual,NAN,100));
    CHECK(!DM_ManualJog(&manual,0.3f,100));
    /* Parallel smoothing starts below the standalone profile's 0.01 rad/s minimum. */
    setup(&manual,&bus);CHECK(DM_ManualJog(&manual,.0001f,100));
    for(uint32_t t=100;t<600&&manual.state!=DM_FAULT;t+=10){
        if(t%40==20)CHECK(DM_ManualJog(&manual,.0001f,t));
        DM_Poll(&manual,t);pump(&manual,&bus,t);
        CHECK(fabsf(manual.command_velocity)<=.000101f);
    }
    CHECK(manual.state==DM_RUNNING);
    setup(&manual,&bus);CHECK(DM_ManualJog(&manual,.025f,100));
    uint32_t guard_now=100;
    for(;guard_now<600&&manual.state!=DM_RUNNING;guard_now+=10){
        if(guard_now%40==20)CHECK(DM_ManualJog(&manual,.025f,guard_now));
        DM_Poll(&manual,guard_now);pump(&manual,&bus,guard_now);
    }
    DM_Frame fast_manual=feedback(&manual,manual.feedback.position,.213f,1,30);
    DM_OnFrame(&manual,&fast_manual,guard_now);CHECK(manual.state==DM_FAULT&&manual.fault==DM_TOO_FAST);
    setup(&manual,&bus);manual.config.kd=2;
    uint32_t budget_now=run_to_running(&manual,&bus);
    manual.manual=true;manual.manual_ms=budget_now;manual.manual_velocity=manual.command_velocity=.2f;
    manual.feedback.velocity=-.2f;manual.target_position=manual.feedback.position+.095f;
    DM_Poll(&manual,budget_now+10);CHECK(manual.fault==DM_OVER_TORQUE);
    test_cancel_slow_precheck();
    test_continuous_manual_bounds();
    test_supply_against_motor_protection();
    test_parameter_reply_is_not_motion_feedback();
    test_pack();
    test_feedback_profile();
    test_full_run();
    test_preflight_failures();
    test_safety_faults();
    test_stop_and_tick_wrap();
    test_receive_deadline_and_existing_limit();
    test_manual_precheck_run_and_release();
    printf("%u checks, %u failures\n", checks, failures);
    return failures ? EXIT_FAILURE : EXIT_SUCCESS;
}

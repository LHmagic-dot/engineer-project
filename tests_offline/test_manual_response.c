/* Replay alternating EN1 inputs through the deployed vector and stop-proof gates. */
#include "mechanism_parallel.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>

typedef struct {
    unsigned t;
    int last[3], first[3], zero[3], reverse[3], attempted[3];
    unsigned proof_delay[3];
    int allowed[3];
    int reject;
} Fixture;
static bool dispatch(void *ctx,unsigned a,int16_t v) {
    Fixture *m=ctx;
    assert(a<3);
    if(v){
        m->attempted[a]++;
        if(m->reject) return false;
        if(a){
            assert(v%10==0 && abs(v)<=250);
            if(!m->first[a])m->first[a]=(int)m->t;
            if(v<0 && !m->reverse[a]){
                assert(m->zero[a] && m->allowed[a]);
                assert(m->t>=(unsigned)m->zero[a]+m->proof_delay[a]);
                m->reverse[a]=(int)m->t;
            }
        }
    } else if(a && !m->zero[a]){
        m->zero[a]=(int)m->t;
    }
    m->last[a]=v;
    return true;
}
static unsigned longest_start, longest_tail, longest_reverse;
static void swap(unsigned offset,int effort,int variant){
    Fixture m={0}; PV_State v;
    PV_Init(&v,dispatch,&m);
    const uint32_t base=UINT32_MAX-700u;
    assert(PV_Arm(&v,base,7));
    uint16_t seq=65530;
    unsigned release=920+offset;
    m.proof_delay[1]=180;
    m.proof_delay[2]=230;
    for(unsigned t=0;t<release+2100;t++){
        m.t=t;
        int16_t req=t<release?effort:t<release+50?0:-effort;
        int16_t vec[3]={700,req,req};
        if(t==release||t==release+50||t%40==0)
            assert(PV_Command(&v,++seq,vec,base+t));
        uint8_t ready=7,proof=1;
        for(unsigned a=1;a<3;a++){
            if(m.zero[a] && t>=(unsigned)m.zero[a]+m.proof_delay[a] && variant!=(int)a){
                m.allowed[a]=1;
                proof|=(uint8_t)(1u<<a);
            }else if(m.zero[a])ready&=(uint8_t)~(1u<<a);
        }
        int prev[3];memcpy(prev,m.last,sizeof prev);
        PV_Poll(&v,base+t,ready,proof);
        assert(!v.fault && v.armed);
        for(unsigned a=1;a<3;a++){
            if(t>=release && !m.reverse[a])assert(m.last[a]>=0 && m.last[a]<=prev[a]);
            if(m.zero[a]&&!m.allowed[a])assert(!m.last[a]);
        }
    }
    for(unsigned a=1;a<3;a++){
        assert(m.zero[a]>=(int)release && m.first[a]>0);
        if((unsigned)m.first[a]>longest_start)longest_start=m.first[a];
        if(m.zero[a]-release>longest_tail)longest_tail=m.zero[a]-release;
        if(variant==(int)a){assert(!m.reverse[a] && v.phase[a]==2);continue;}
        assert(m.reverse[a] && m.last[a]==-effort);
        if(m.reverse[a]-release>longest_reverse)longest_reverse=m.reverse[a]-release;
    }
}
static void no_unplayed_step(void){
    Fixture m={0};PV_State v;
    PV_Init(&v,dispatch,&m);
    int16_t req[3]={0,150,150},idle[3]={0};
    assert(PV_Arm(&v,0,7) && PV_Command(&v,1,req,0));
    PV_Poll(&v,0,7,7);
    assert(PV_Command(&v,2,idle,1));
    for(unsigned t=1;t<=90;t++){m.t=t;PV_Poll(&v,t,7,1);}
    assert(!v.active && !m.zero[1] && !m.zero[2] && !v.fault);
    /* An attempted write with uncertain disposition still requires stop proof. */
    m.reject=1;
    assert(PV_Command(&v,3,req,92));
    for(unsigned t=92;t<220;t++){
        m.t=t;
        if(t%40==0)assert(PV_Command(&v,(uint16_t)t,req,t));
        PV_Poll(&v,t,7,1);
        if(m.attempted[1]||m.attempted[2])break;
    }
    unsigned tried=m.attempted[1]?1:2;
    assert(m.attempted[tried] && !v.fault);
    m.reject=0;
    assert(PV_Command(&v,300,idle,m.t+1));
    for(unsigned t=m.t+1;t<260;t++){m.t=t;PV_Poll(&v,t,7,1);}
    assert(v.phase[tried]==2 && m.zero[tried]);
}
static void alternating(void){
    for(unsigned offset=0;offset<39;offset++){
        Fixture m={0}; PV_State v; PV_Init(&v,dispatch,&m);
        assert(PV_Arm(&v,0,7));
        m.reverse[1]=m.reverse[2]=-1; /* repeated stops verified in the loop */
        int wanted=1, direction[3]={0}, changes[3]={0};
        uint16_t seq=0;
        for(unsigned t=0;t<3200u+offset;t++){
            m.t=t;
            unsigned phase=t<offset?0u:(t-offset)/400u;
            unsigned elapsed=t<offset?0u:(t-offset)%400u;
            wanted=phase%2u?-1:1;
            int16_t command=elapsed<345?140*wanted:0;
            int16_t vec[3]={0,command,command};
            if(t%40u==0||elapsed==345||!elapsed)
                assert(PV_Command(&v,++seq,vec,t));
            unsigned proof=1;
            for(unsigned i=1;i<=2;i++){
                if(m.zero[i] && t>=(unsigned)m.zero[i]+180){
                    m.allowed[i]=1;
                    proof|=1u<<i;
                }
            }
            PV_Poll(&v,t,7,proof);
            assert(!v.fault);
            for(unsigned i=1;i<=2;i++){
                if(m.zero[i] && v.phase[i]!=2){assert(m.allowed[i]);m.zero[i]=0;m.allowed[i]=0;}
                if(abs(m.last[i])>=80 && (m.last[i]>0?1:-1)!=direction[i]){
                    assert(direction[i]==0||m.last[i]*direction[i]<0);
                    direction[i]=m.last[i]>0?1:-1;changes[i]++;
                }
            }
        }
        if(changes[1]<8||changes[2]<8){
            printf("alternating 345ms press/55ms gap: at least 0.8 rpm K=%d L=%d out of 8\n",changes[1],changes[2]);
            exit(2);
        }
    }
}
int main(void) {
    alternating();
    puts("PASS 39 phases x 8 alternating stepper requests at 345/55 ms, both commanded over 0.8 RPM or equal");
    for(unsigned i=0;i<39;i++){
        swap(i,150,0); swap(i,250,0);swap(i,150,1);swap(i,150,2);
    }
    printf("EN1 phase sweep start=%ums release-to-zero=%ums reverse-with-proof=%ums\n",
           longest_start,longest_tail,longest_reverse);
    fflush(stdout);
    if(longest_start>110 || longest_tail>175 || longest_reverse>505)return 1;
    no_unplayed_step();
    puts("PASS EN1 bounded reversal, withheld proof, interrupted starts, timestamp and sequence wrap");
    return 0;
}


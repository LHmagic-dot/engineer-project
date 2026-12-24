#include "ops.h"
#include <stdio.h>
#include <stdlib.h>
/* stdin lines: ms quiet hex_frame, '-' means tick, '!' means transport error */
int main(void){
    Ops s;Ops_Init(&s);unsigned ms,quiet;char msg[192];
    while(scanf("%u %u %191s",&ms,&quiet,msg)==3){
        Ops_Tick(&s,ms);
        if(*msg=='!')Ops_Fault(&s);
        else if(*msg!='-'){
            for(unsigned i=0;msg[i];i+=2){
                unsigned x;
                if(!msg[i+1] || sscanf(msg+i,"%2x",&x)!=1)return 3;
                Ops_Byte(&s,(uint8_t)x,ms,(OpsQuiet)quiet);
            }
        }
        OpsView v;int ok=Ops_Pose(&s,ms,&v);
        printf("%d %d %u %u %d %d %d %d %d %u %u %u %u %u %u %u\n",
            ok,v.live,v.learning,v.raw.seq,v.raw.x100,v.raw.y100,v.raw.yaw1000,v.corrected_mdeg,
            (int)(v.bias_mdeg_s*1000),v.epoch,v.frames,v.gaps,v.corrupt,v.reject,v.stale,v.io);
    }
    return ferror(stdin)?2:0;
}

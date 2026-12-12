/* Offline only: compiled with the same pure C module as the firmware. */
#include "competition_task.h"
#include <stdio.h>
#include <string.h>
int main(int argc,char **argv)
{
    static const char *const names[]={"","红","黄","蓝","绿","黑","浅蓝"};
    static const char *const zones[]={"原料","车载","粗加工","暂存"};
    CompetitionTask task;
    if(argc!=2 || !CompetitionTask_Parse(&task,(const uint8_t *)argv[1],strlen(argv[1]))){
        fprintf(stderr,"任务码无效。请核对两批颜色和加工位，例如 452+321+254+312。\n");
        return 1;
    }
    printf("任务码 %s   离线预演，无硬件动作\n",task.code);
    for(unsigned n=0;n<TASK_TRANSFERS;++n){
        TaskTransfer x;
        if(!CompetitionTask_Transfer(&task,n,&x))return 2;
        if(n%12==0)printf("\n第 %u 批\n",x.batch);
        printf("%02u  %s(%u)  %s",n+1,names[x.color],x.color,zones[x.from]);
        if(x.from_slot)printf("%u",x.from_slot);
        printf(" -> %s%u",zones[x.to],x.to_slot);
        if(x.layer)printf("  第%u层",x.layer);
        puts("");
    }
    puts("\n预演结束。车载位为逻辑顺序，实际抓放次数需传感器确认。");
    return 0;
}

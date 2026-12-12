#include "competition_task.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static void simulate(const CompetitionTask *task)
{
    uint8_t carrier[4]={0}, process[4]={0}, base[4]={0}, top[4]={0};
    TaskTransfer x;
    for(unsigned n=0;n<TASK_TRANSFERS;++n){
        assert(CompetitionTask_Transfer(task,n,&x));
        unsigned b=n/12, i=n%3, stage=(n/3)%4;
        unsigned color=task->code[8*b+i]-'0', slot=task->code[8*b+4+i]-'0';
        assert(x.batch==b+1 && x.color==color);
        assert(x.to_slot>=1 && x.to_slot<=3 && x.from_slot<=3);
        assert((stage==3) == (x.layer!=0));
        if(stage==0){
            assert(x.from==ZONE_SOURCE && !x.from_slot && x.to==ZONE_CARRIER);
            assert(!carrier[x.to_slot]);carrier[x.to_slot]=color;
        }else if(stage==2){
            assert(x.from==ZONE_PROCESS && x.from_slot==slot && process[slot]==color);
            assert(x.to==ZONE_CARRIER && !carrier[x.to_slot]);
            process[slot]=0;carrier[x.to_slot]=color;
        }else{
            assert(x.from==ZONE_CARRIER && carrier[x.from_slot]==color);
            carrier[x.from_slot]=0;
            if(stage==1){
                assert(x.to==ZONE_PROCESS && x.to_slot==slot && !process[slot]);
                process[slot]=color;
            }else{
                assert(x.to==ZONE_STORAGE && x.layer==b+1);
                if(!b){
                    assert(x.to_slot==slot && !base[slot]);base[slot]=color;
                }else{
                    assert(base[x.to_slot]==color && !top[x.to_slot]);
                    top[x.to_slot]=color;
                }
            }
        }
    }
    for(unsigned i=1;i<=3;++i)assert(!carrier[i] && !process[i] && base[i] && top[i]==base[i]);
    assert(!CompetitionTask_Transfer(task,TASK_TRANSFERS,&x));
}

int main(void)
{
    static const char *const perm[]={"123","132","213","231","312","321"};
    uint8_t code[]="452+321+254+312";
    CompetitionTask task={0};
    TaskTransfer x;
    assert(!CompetitionTask_Transfer(&task,0,&x));
    assert(!CompetitionTask_Parse(NULL,code,15) && !CompetitionTask_Parse(&task,NULL,15));
    assert(!CompetitionTask_Parse(&task,code,14) && !CompetitionTask_Parse(&task,code,16));
    assert(CompetitionTask_Parse(&task,code,15));
    CompetitionTask saved=task;
    for(unsigned i=0;i<15;++i){
        uint8_t original=code[i];
        for(unsigned byte=0;byte<256;++byte)if(byte!=original){
            code[i]=(uint8_t)byte;
            assert(!CompetitionTask_Parse(&task,code,15));
            assert(!memcmp(&task,&saved,sizeof task));
        }
        code[i]=original;
    }
    unsigned count=0;
    for(char a='1';a<='6';++a)for(char b='1';b<='6';++b)for(char c='1';c<='6';++c){
        if(a==b || a==c || b==c)continue;
        code[0]=a;code[1]=b;code[2]=c;
        for(unsigned p=0;p<6;++p)for(unsigned q=0;q<6;++q)for(unsigned r=0;r<6;++r){
            memcpy(code+4,perm[p],3);memcpy(code+12,perm[r],3);
            for(unsigned i=0;i<3;++i)code[8+i]=code[perm[q][i]-'1'];
            assert(CompetitionTask_Parse(&task,code,15) && !memcmp(code,task.code,16));
            simulate(&task);++count;
        }
    }
    assert(count==25920);
    puts("PASS: 25920 plans x 24 transfers, 3825 single-byte corruptions rejected");
    return 0;
}

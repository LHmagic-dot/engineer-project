/* Offline screen rendering and project-specific safety rules. */
#include "tjc6_ui.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define check(x) do{if(!(x)){fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x);exit(1);}}while(0)
static void drain(tjc6_ui_t *u){
 char cmd[96];unsigned count=0;
 while(Tjc6Ui_Next(u,cmd,sizeof cmd)){
  check(++count<20000);
  if(!strncmp(cmd,"fill ",5)){
   unsigned x,y,w,h,c;check(sscanf(cmd,"fill %u,%u,%u,%u,%u",&x,&y,&w,&h,&c)==5);
   check(w&&h&&x+w<=480&&y+h<=272&&c<65536);
  }
  check(strncmp(cmd,"page ",5)!=0);Tjc6Ui_Ack(u);
 }
 check(u->locked);
}
int main(void){
 tjc6_ui_t u;char cmd[96];Tjc6Ui_Init(&u);
 const char *lock[]={"bkcmd=3","tsw 255,0","vis 255,0","ref_stop"};
 for(unsigned i=0;i<4;i++){check(Tjc6Ui_Next(&u,cmd,sizeof cmd));check(!strcmp(cmd,lock[i]));Tjc6Ui_Ack(&u);}
 drain(&u);check(u.item_count==4&&!u.value.task_valid);
 for(unsigned i=0;i<4;i++){check(u.items[i].x==116+i*62);check(u.items[i].y==94);}
 unsigned frames=u.frames;Tjc6Ui_Touch(&u);check(!Tjc6Ui_Next(&u,cmd,sizeof cmd));
 check(u.frames==frames && u.touch_ignored==1);
 check(Tjc6Ui_SetTask(&u,"452+321+254+312")==0);drain(&u);
 check(Tjc6Ui_ShowResults(&u,1,1)<0);check(Tjc6Ui_SetCounts(&u,12,13)==0);
 check(!Tjc6Ui_Next(&u,cmd,sizeof cmd));
 check(Tjc6Ui_ShowResults(&u,0,1)<0 && Tjc6Ui_ShowResults(&u,1,0)<0);
 check(Tjc6Ui_ShowResults(&u,1,1)==0);drain(&u);check(u.value.view==TJC6_VIEW_RESULT);
 Tjc6Ui_Touch(&u);check(u.value.view==TJC6_VIEW_RESULT);
 Tjc6Ui_ShowTask(&u);drain(&u);check(u.value.view==TJC6_VIEW_TASK);
 check(Tjc6Ui_SetTask(&u,"123+321+123+312")==0);check(!u.value.counts_valid);
 check(Tjc6Ui_SetTask(&u,"123+321")==-1);check(Tjc6Ui_SetCounts(&u,100,0)==-1);
 drain(&u);Tjc6Ui_Invalidate(&u);check(Tjc6Ui_Next(&u,cmd,sizeof cmd)&&!strcmp(cmd,"bkcmd=3"));
 drain(&u);Tjc6Ui_Demo(&u,1);drain(&u);check(u.value.view==TJC6_VIEW_DEMO_RESULT&&!u.value.counts_valid);
 Tjc6Ui_Demo(&u,0);drain(&u);check(u.value.view==TJC6_VIEW_DEMO_TASK);
 puts("PASS: screen waiting layout, pixel bounds, touch lock, result gates and isolated demo states");return 0;
}

#include "tjc6_ui.h"
#include "tjc6_assets.h"
#include <string.h>
#include <stdio.h>
enum {BG=TJC6_BACKGROUND,FG=TJC6_FOREGROUND,MINT=TJC6_ACCENT};
static int results(const tjc6_values_t *v){return v->view==TJC6_VIEW_RESULT || v->view==TJC6_VIEW_DEMO_RESULT;}
static int waiting(const tjc6_values_t *v){return !results(v) && v->view!=TJC6_VIEW_DEMO_TASK && !v->task_valid;}
void Tjc6Ui_Init(tjc6_ui_t *u){memset(u,0,sizeof *u);u->revision=1;}
void Tjc6Ui_Invalidate(tjc6_ui_t *u){u->locked=0;u->active=0;u->render_revision=0;}
void Tjc6Ui_Touch(tjc6_ui_t *u){u->touch_ignored++;}
int Tjc6Ui_SetTask(tjc6_ui_t *u,const char *task){
    if(!u || !task)return -1;
    for(unsigned i=0;i<15;i++){
        if(i==3 || i==7 || i==11){if(task[i]!='+')return -1;}
        else if(task[i]<'0' || task[i]>'9')return -1;
    }
    if(task[15])return -1;
    if(!u->value.task_valid || memcmp(u->value.task,task,16)){
        memcpy(u->value.task,task,16);u->value.task_valid=1;
        u->value.counts_valid=0;u->value.view=TJC6_VIEW_TASK;u->revision++;
        /* The driver serializes any in-flight ACK before the next frame. */
        Tjc6Ui_Invalidate(u);
    }
    return 0;
}
int Tjc6Ui_SetCounts(tjc6_ui_t *u,uint32_t pick,uint32_t place){
    if(!u || pick>99 || place>99)return -1;
    int changed=!u->value.counts_valid || pick!=u->value.pick || place!=u->value.place;
    u->value.pick=(uint8_t)pick;u->value.place=(uint8_t)place;u->value.counts_valid=1;
    if(changed && u->value.view==TJC6_VIEW_RESULT)u->revision++;
    return 0;
}
int Tjc6Ui_ShowResults(tjc6_ui_t *u,int completed,int returned){
    if(!u || completed!=1 || returned!=1 || !u->value.task_valid || !u->value.counts_valid)return -1;
    if(u->value.view!=TJC6_VIEW_RESULT){u->value.view=TJC6_VIEW_RESULT;u->revision++;}
    return 0;
}
void Tjc6Ui_ShowTask(tjc6_ui_t *u){
    if(u->value.view!=TJC6_VIEW_TASK){u->value.view=TJC6_VIEW_TASK;u->revision++;}
}
void Tjc6Ui_Demo(tjc6_ui_t *u,int result_page){
    uint8_t view=result_page ? TJC6_VIEW_DEMO_RESULT : TJC6_VIEW_DEMO_TASK;
    if(u->value.view!=view){u->value.view=view;u->revision++;}
}
static void add(tjc6_ui_t *u,unsigned glyph,unsigned x,unsigned y,unsigned color){
    if(u->item_count>=sizeof u->items/sizeof u->items[0])return;
    u->items[u->item_count++]=(tjc6_item_t){(uint16_t)glyph,(uint16_t)x,(uint16_t)y,(uint16_t)color};
}
static void prepare(tjc6_ui_t *u){
    u->snapshot=u->value;u->render_revision=u->revision;
    u->step=0;u->item=0;u->rectangle=0;u->item_count=0;u->active=1;
    if(results(&u->snapshot)){
        static const uint8_t labels[2][5]={{21,22,23,24,25},{21,22,26,27,25}};
        for(unsigned row=0;row<2;row++){
            for(unsigned i=0;i<5;i++)add(u,labels[row][i],20+i*62,24+row*140,FG);
            unsigned n=u->snapshot.view==TJC6_VIEW_DEMO_RESULT ? 0 : row ? u->snapshot.place : u->snapshot.pick;
            add(u,11+n/10,354,20+row*140,MINT);add(u,11+n%10,408,20+row*140,MINT);
        }
    }else if(u->snapshot.task_valid || u->snapshot.view==TJC6_VIEW_DEMO_TASK){
        const char *code=u->snapshot.view==TJC6_VIEW_DEMO_TASK ? "452+321+254+312" : u->snapshot.task;
        for(unsigned row=0;row<2;row++){
            unsigned start=row ? 8 : 0,end=row ? 15 : 8,x=28;
            for(unsigned i=start;i<end;i++){
                unsigned glyph=code[i]=='+' ? 10 : (unsigned)(code[i]-'0');
                add(u,glyph,x,24+row*140+(glyph==10 ? 9 : 0),glyph==10 ? MINT : FG);
                x+=tjc6_glyphs[glyph].width+4;
            }
        }
    }else{
        for(unsigned i=0;i<4;i++)add(u,28+i,116+i*62,94,FG);
    }
}
int Tjc6Ui_Next(tjc6_ui_t *u,char *command,size_t capacity){
    if(!u || !command || capacity<64)return 0;
    if(!u->active){if(u->render_revision==u->revision && u->locked)return 0;prepare(u);}
    static const char *lock[]={"bkcmd=3","tsw 255,0","vis 255,0","ref_stop"};
    if(u->step<4){(void)snprintf(command,capacity,"%s",lock[u->step]);return 1;}
    if(u->step==4){(void)snprintf(command,capacity,"cls %u",BG);return 1;}
    if(u->step==5){
        const tjc6_background_t *background=waiting(&u->snapshot) ? tjc6_bg_wait : results(&u->snapshot) ? tjc6_bg_result : tjc6_bg_task;
        unsigned count=waiting(&u->snapshot) ? sizeof(tjc6_bg_wait)/sizeof(tjc6_bg_wait[0]) : results(&u->snapshot) ? sizeof(tjc6_bg_result)/sizeof(tjc6_bg_result[0]) : sizeof(tjc6_bg_task)/sizeof(tjc6_bg_task[0]);
        if(u->rectangle<count){
            const tjc6_background_t *b=&background[u->rectangle];
            (void)snprintf(command,capacity,"fill %u,%u,%u,%u,%u",b->x,b->y,b->w,b->h,b->color);
            return 1;
        }
        u->step=6;u->rectangle=0;
    }
    while(u->item<u->item_count){
        const tjc6_item_t *item=&u->items[u->item];
        const tjc6_glyph_t *g=&tjc6_glyphs[item->glyph];
        if(u->rectangle<g->count){
            const tjc6_rect_t *r=&tjc6_rects[g->first+u->rectangle];
            (void)snprintf(command,capacity,"fill %u,%u,%u,%u,%u",item->x+r->x,item->y+r->y,r->w,r->h,item->color);
            return 1;
        }
        u->item++;u->rectangle=0;
    }
    u->active=0;u->frames++;return 0;
}
void Tjc6Ui_Ack(tjc6_ui_t *u){
    if(!u->active)return;
    if(u->step==5)u->rectangle++;
    else if(u->step<5){u->step++;if(u->step==4)u->locked=1;}
    else u->rectangle++;
}

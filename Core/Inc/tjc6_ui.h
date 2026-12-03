#ifndef TJC6_UI_H
#define TJC6_UI_H
#include <stdint.h>
#include <stddef.h>
enum {TJC6_VIEW_TASK=0,TJC6_VIEW_RESULT,TJC6_VIEW_DEMO_TASK,TJC6_VIEW_DEMO_RESULT};
typedef struct {char task[16];uint8_t task_valid,counts_valid,pick,place,view;} tjc6_values_t;
typedef struct {uint16_t glyph,x,y,color;} tjc6_item_t;
typedef struct {
    tjc6_values_t value,snapshot;
    uint32_t revision,render_revision,frames,touch_ignored;
    uint16_t step,item,rectangle,item_count;
    uint8_t locked,active;
    tjc6_item_t items[16];
} tjc6_ui_t;
void Tjc6Ui_Init(tjc6_ui_t *u);
void Tjc6Ui_Invalidate(tjc6_ui_t *u);
int Tjc6Ui_SetTask(tjc6_ui_t *u,const char *task);
int Tjc6Ui_SetCounts(tjc6_ui_t *u,uint32_t pick,uint32_t place);
int Tjc6Ui_ShowResults(tjc6_ui_t *u,int completed,int returned);
void Tjc6Ui_ShowTask(tjc6_ui_t *u);
void Tjc6Ui_Demo(tjc6_ui_t *u,int result_page);
void Tjc6Ui_Touch(tjc6_ui_t *u);
int Tjc6Ui_Next(tjc6_ui_t *u,char *command,size_t capacity);
void Tjc6Ui_Ack(tjc6_ui_t *u);
#endif

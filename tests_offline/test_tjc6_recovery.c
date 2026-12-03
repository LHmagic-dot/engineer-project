/* Actual screen driver + renderer with offline HAL stubs. No serial/device I/O. */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define __MAIN_H
#define __UART_IO_H__
typedef int HAL_StatusTypeDef;
typedef struct {uint32_t Channel,Direction,PeriphInc,MemInc,PeriphDataAlignment,
 MemDataAlignment,Mode,Priority,FIFOMode;} FakeDmaInit;
typedef struct {void *Instance;FakeDmaInit Init;uint16_t remaining;} DMA_HandleTypeDef;
typedef struct {uint32_t BaudRate,WordLength,StopBits,Parity,Mode,HwFlowCtl,OverSampling;} FakeUartInit;
typedef struct {void *Instance;FakeUartInit Init;DMA_HandleTypeDef *hdmarx;uint32_t gState;} UART_HandleTypeDef;
typedef struct {uint32_t Pin,Mode,Pull,Speed,Alternate;} GPIO_InitTypeDef;
#define HAL_OK 0
#define HAL_ERROR 1
#define HAL_BUSY 2
#define HAL_UART_STATE_READY 0
#define HAL_UART_STATE_BUSY_TX 1
#define USART6 ((void *)6)
#define DMA2_Stream1 ((void *)21)
#define GPIOC ((void *)3)
#define GPIO_PIN_6 64u
#define GPIO_PIN_7 128u
#define GPIO_MODE_AF_PP 1u
#define GPIO_PULLUP 1u
#define GPIO_SPEED_FREQ_LOW 0u
#define GPIO_AF8_USART6 8u
#define UART_WORDLENGTH_8B 8u
#define UART_STOPBITS_1 1u
#define UART_PARITY_NONE 0u
#define UART_MODE_TX_RX 3u
#define UART_HWCONTROL_NONE 0u
#define UART_OVERSAMPLING_16 16u
#define DMA_CHANNEL_5 5u
#define DMA_PERIPH_TO_MEMORY 0u
#define DMA_PINC_DISABLE 0u
#define DMA_MINC_ENABLE 1u
#define DMA_PDATAALIGN_BYTE 0u
#define DMA_MDATAALIGN_BYTE 0u
#define DMA_CIRCULAR 1u
#define DMA_PRIORITY_LOW 0u
#define DMA_FIFOMODE_DISABLE 0u
#define USART6_IRQn 6
#define DMA2_Stream1_IRQn 21
#define __HAL_RCC_GPIOC_CLK_ENABLE() ((void)0)
#define __HAL_RCC_USART6_CLK_ENABLE() ((void)0)
#define __HAL_RCC_DMA2_CLK_ENABLE() ((void)0)
#define __HAL_LINKDMA(u,f,d) ((u)->f=&(d))
#define __HAL_DMA_GET_COUNTER(d) ((d)->remaining)
static uint32_t fake_ms;
static unsigned probes,abort_while_tx;
static char sent_command[192];
uint32_t HAL_GetTick(void){return fake_ms;}
HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *u){u->gState=HAL_UART_STATE_READY;return HAL_OK;}
HAL_StatusTypeDef HAL_UART_DMAStop(UART_HandleTypeDef *u){if(u->gState!=HAL_UART_STATE_READY)abort_while_tx++;return HAL_OK;}
HAL_StatusTypeDef HAL_UART_DeInit(UART_HandleTypeDef *u){u->gState=HAL_UART_STATE_READY;return HAL_OK;}
HAL_StatusTypeDef HAL_DMA_DeInit(DMA_HandleTypeDef *d){(void)d;return HAL_OK;}
HAL_StatusTypeDef HAL_DMA_Init(DMA_HandleTypeDef *d){(void)d;return HAL_OK;}
HAL_StatusTypeDef HAL_UART_Receive_DMA(UART_HandleTypeDef *u,uint8_t *b,uint16_t n){(void)b;u->hdmarx->remaining=n;return HAL_OK;}
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *u,uint8_t *b,uint16_t n){
 if(u->gState!=HAL_UART_STATE_READY)return HAL_BUSY;
 if(n<3 || n>=sizeof sent_command)return HAL_ERROR;
 memcpy(sent_command,b,n-3);sent_command[n-3]=0;
 if(!strcmp(sent_command,"connect"))probes++;
 u->gState=HAL_UART_STATE_BUSY_TX;return HAL_OK;
}
void HAL_GPIO_Init(void *port,GPIO_InitTypeDef *g){(void)port;(void)g;}
void HAL_NVIC_SetPriority(int irq,int a,int b){(void)irq;(void)a;(void)b;}
void HAL_NVIC_EnableIRQ(int irq){(void)irq;}
void HAL_UART_IRQHandler(UART_HandleTypeDef *u){(void)u;}
void HAL_DMA_IRQHandler(DMA_HandleTypeDef *d){(void)d;}
void Uart1_Puts(const char *s){(void)s;}
#include "../Core/Src/tjc6_screen.c"
#define check(x) do{if(!(x)){fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x);exit(1);}}while(0)

static void finish_tx(void){screen.gState=HAL_UART_STATE_READY;}
static void fixture(uint32_t now){
 fake_ms=now;initialized=connected=have_page=pending=retries=canvas_page=page_restore=0;
 restart_pending=retry_wait=0;probe_time=rate_started=sent_at=poll_time=reconnect_at=0;
 probes=abort_while_tx=0;memset(sent_command,0,sizeof sent_command);Tjc6_Init();
}
static void inject(const uint8_t *data,size_t n){
 uint16_t pos=(uint16_t)((sizeof rx_dma-receiver.remaining)%sizeof rx_dma);
 for(size_t i=0;i<n;i++){rx_dma[pos]=data[i];pos=(uint16_t)((pos+1)%sizeof rx_dma);}
 receiver.remaining=(uint16_t)(sizeof rx_dma-pos);
}
static void live_connection(unsigned rate,uint32_t now){
 fixture(now-10000u);g_tjc6_diag.rate_index=rate;check(open_port(rates[rate])==HAL_OK);
 connected=have_page=1;pending=0;retry_wait=0;g_tjc6_diag.stage=40;fake_ms=now;
}
static void reconnect_tests(void){
 const unsigned indices[]={0,3};
 for(unsigned i=0;i<2;i++){
  live_connection(indices[i],10000u);uint32_t baud=screen.Init.BaudRate;
  const uint8_t reset[]={0x88,0xff,0xff,0xff};inject(reset,sizeof reset);Tjc6_Service();
  check(!connected);fake_ms+=999u;Tjc6_Service();check(probes==0);
  fake_ms++;Tjc6_Service();
  check(screen.Init.BaudRate==baud);check(probes==1);check(abort_while_tx==0);
  finish_tx();
  const uint8_t comok[]="comok 2,TJC4827T143_011C,test\xff\xff\xff";
  inject(comok,sizeof comok-1);fake_ms++;Tjc6_Service();check(connected);
 }
 /* Same recovery after ACK retries, not just a power-on notification. */
 live_connection(0,10000);pending=WAIT_UI;retries=2;sent_at=9000;Tjc6_Service();
 check(!connected);fake_ms+=1000;Tjc6_Service();check(screen.Init.BaudRate==9600 && probes==1);
 live_connection(3,10000);Tjc6_Error();Tjc6_Service();check(!connected);
 fake_ms+=1000;Tjc6_Service();check(screen.Init.BaudRate==38400 && probes==1);
 /* Tick wrap cannot make backoff expire immediately. */
 live_connection(0,0xfffffff0u);lose_link(fake_ms);Tjc6_Service();check(probes==0);
 fake_ms+=1000;Tjc6_Service();check(probes==1 && screen.Init.BaudRate==9600);
}
static void scan_tests(void){
 fixture(0);
 for(fake_ms=0;fake_ms<=30000;fake_ms+=100){finish_tx();Tjc6_Service();}
 unsigned before=probes;
 for(;fake_ms<=36000;fake_ms+=100){finish_tx();Tjc6_Service();}
 check(probes>before);check(!g_tjc6_diag.scan_done);check(abort_while_tx==0);
 /* A probe becoming due at the scan boundary must not be sent then aborted. */
 fixture(0);retry_wait=0;fake_ms=2700;probe_time=0;rate_started=0;
 Tjc6_Service();check(abort_while_tx==0);
 /* An unsupported screen remains deliberately blocked, not endlessly probed. */
 fixture(0);const uint8_t wrong[]="comok 2,OTHER_MODEL\xff\xff\xff";
 inject(wrong,sizeof wrong-1);Tjc6_Service();check(g_tjc6_diag.stage==81);
 unsigned count=probes;fake_ms=90000;Tjc6_Service();check(probes==count);
}
static void preemption_tests(void){
 fixture(0);Tjc6Ui_Demo(&ui,0);char cmd[96];
 check(Tjc6Ui_Next(&ui,cmd,sizeof cmd));check(ui.snapshot.view==TJC6_VIEW_DEMO_TASK);
 pending=WAIT_UI;check(Tjc6_SetTask("123+321+123+312")==0);
 /* ACK for an already submitted old command must not advance the new frame. */
 Tjc6Ui_Ack(&ui);check(Tjc6Ui_Next(&ui,cmd,sizeof cmd));
 check(ui.snapshot.view==TJC6_VIEW_TASK);
 check(!strcmp(ui.snapshot.task,"123+321+123+312"));check(!strcmp(cmd,"bkcmd=3"));
 Tjc6Ui_Ack(&ui);uint16_t step=ui.step;
 check(Tjc6_SetTask("123+321+123+312")==0);check(ui.active && ui.step==step);
 check(Tjc6_SetTask("bad")==-1);check(ui.active && ui.step==step);
 /* A new task also replaces a waiting or previous real-task snapshot. */
 check(Tjc6_SetTask("321+123+312+231")==0);Tjc6Ui_Ack(&ui);
 check(Tjc6Ui_Next(&ui,cmd,sizeof cmd));check(!strcmp(ui.snapshot.task,"321+123+312+231"));
 /* Through the real driver: preserve the old UART transfer, ignore its ACK
  * for render progress, then start the new frame at its very first command. */
 live_connection(0,10000);Tjc6Ui_Demo(&ui,0);Tjc6_Service();
 check(pending==WAIT_UI && screen.gState==HAL_UART_STATE_BUSY_TX);
 check(ui.snapshot.view==TJC6_VIEW_DEMO_TASK);
 check(Tjc6_SetTask("123+321+123+312")==0);
 fake_ms++;Tjc6_Service();check(screen.gState==HAL_UART_STATE_BUSY_TX);
 check(!ui.active);check(abort_while_tx==0);
 finish_tx();const uint8_t ack[]={1,0xff,0xff,0xff};inject(ack,sizeof ack);
 fake_ms++;Tjc6_Service();
 check(pending==WAIT_UI && ui.snapshot.view==TJC6_VIEW_TASK && ui.step==0);
 check(!strcmp(sent_command,"bkcmd=3"));
 finish_tx();inject(ack,sizeof ack);fake_ms+=2;Tjc6_Service();
 check(ui.step==1 && !strcmp(sent_command,"tsw 255,0"));
 /* An unacknowledged obsolete command remains bounded by existing retries;
  * it may not keep the obsolete multi-command render frame alive. */
 check(Tjc6_SetTask("321+123+312+231")==0);
 finish_tx();fake_ms+=501;Tjc6_Service();check(retries==1 && !ui.active);
 finish_tx();inject(ack,sizeof ack);fake_ms+=2;Tjc6_Service();
 check(!strcmp(ui.snapshot.task,"321+123+312+231"));check(ui.step==0);
 /* The debugger preview mailbox cannot replace real task data. */
 for(uint32_t command=1;command<=2;command++){
  g_tjc6_control.command=command;g_tjc6_control.request=command;control();
  check(g_tjc6_control.response==command && g_tjc6_control.status==2);
  check(ui.value.view==TJC6_VIEW_TASK && !strcmp(ui.value.task,"321+123+312+231"));
 }
}
int main(int argc,char **argv){
 const char *which=argc>1?argv[1]:"all";
 if(!strcmp(which,"all")||!strcmp(which,"reconnect"))reconnect_tests();
 if(!strcmp(which,"all")||!strcmp(which,"scan"))scan_tests();
 if(!strcmp(which,"all")||!strcmp(which,"preemption"))preemption_tests();
 puts("PASS: screen recovery, scan retry, real-task preemption and stale ACK safety");return 0;
}

/* Real Pi frame parser and App callback, fake DMA/screen, no actuators. */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define __MAIN_H
typedef struct { int unused; } UART_HandleTypeDef;
uint32_t HAL_GetTick(void);
#include "../Core/Src/app.c"
#include "../Core/Src/pi_link.c"
static uint8_t dma[PI_DMA_SIZE];
static uint16_t pos;
static char line[128], shown[16];
static unsigned replies, displays;
uint32_t HAL_GetTick(void){return 0;}
const uint8_t *Pi_DmaBuffer(void){return dma;}
uint16_t Pi_DmaWritePos(void){return pos;}
bool Pi_Write(const void *p,uint32_t n){
    assert(n==5 && !memcmp(p,"\xa5\x02OK\x5a",5));++replies;return true;
}
void Uart1_Puts(const char *s){snprintf(line,sizeof line,"%s",s);}
bool Uart1_Write(const void *p,uint32_t n){(void)p;(void)n;return true;}
int Tjc6_SetTask(const char *s){memcpy(shown,s,16);++displays;return 0;}
void Tjc6_Init(void){}
void Tjc6_Service(void){}
static unsigned ops_init,ops_calls;
void OpsPort_Init(void){ops_init++;}
void OpsPort_Service(void){ops_calls++;}
void CanBridge_Init(void){}
void CanBridge_Service(void){}
void Mechanism_Init(void){}
void Mechanism_Service(void){}
void UartIo_Init(void){}
void Slcan_Init(void){}
void Slcan_Service(void){}
static void send_code(const char *code){
    dma[pos++]=0xa5;dma[pos++]=1;
    memcpy(dma+pos,code,15);pos+=15;
    dma[pos++]=0x5a;App_Loop();App_ReportTask();
}
int main(void){
    App_Init();App_ReportTask();
    assert(strstr(line,"last_ok=0,rejected=0,code=-,stack=000,auto=0"));
    send_code("452+321+254+312");
    assert(!strcmp(line,"Q,last_ok=1,rejected=0,code=452+321+254+312,stack=123,auto=0\r"));
    send_code("452+321+256+312");
    assert(replies==2 && displays==1 && !strcmp(shown,"452+321+254+312"));
    assert(strstr(line,"last_ok=0,rejected=1,code=452+321+254+312,stack=123"));
    send_code("123+123+321+231");
    assert(replies==3 && displays==2 && strstr(line,"last_ok=1,rejected=1,code=123+123+321+231,stack=321"));
    assert(ops_init==1 && ops_calls==3);
    puts("PASS: Pi transport ACK, invalid payload isolation, preview and screen update");
    return 0;
}

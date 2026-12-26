/* Portable exercise of the real DMA service, wheel gates and UART formatter.
   No HAL, serial or SWD access. A mock peripheral is clocked in 10 ms steps. */
#include "ops_port.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#define __CAN_BRIDGE_H__
#define __UART_IO_H__
static struct {unsigned CR1,CR2,CR3,BRR,SR,DR;} uart;
static struct {unsigned LISR,LIFCR;} dma;
static struct {unsigned CR,PAR,M0AR,NDTR,FCR;} stream;
#define USART3 (&uart)
#define DMA1 (&dma)
#define DMA1_Stream1 (&stream)
#define DMA_SxCR_EN 1
#define DMA_SxCR_MINC 1024
#define DMA_SxCR_CIRC 256
#define USART_CR3_DMAR 64
#define USART_CR1_UE 8192
#define USART_CR1_RE 4
#define __HAL_RCC_GPIOB_CLK_ENABLE()
#define __HAL_RCC_DMA1_CLK_ENABLE()
#define __HAL_RCC_USART3_CLK_ENABLE()
#define __DMB()
#define GPIOB 2
#define GPIO_PIN_11 2048
#define GPIO_MODE_AF_PP 2
#define GPIO_PULLUP 1
#define GPIO_SPEED_FREQ_HIGH 3
#define GPIO_AF7_USART3 7
typedef struct {int Pin,Mode,Pull,Speed,Alternate;} GPIO_InitTypeDef;
static void HAL_GPIO_Init(int port,GPIO_InitTypeDef *g){
    assert(port==GPIOB && g->Pin==GPIO_PIN_11 && g->Alternate==7);
}
static uint32_t HAL_RCC_GetPCLK1Freq(void){return 42000000;}
#ifndef TEST_OPS_PIPELINE
static unsigned tick,expired,recent,opened;
static char wire[270];
static uint32_t HAL_GetTick(void){return tick;}
static unsigned CanBridge_WheelTimeoutMask(void){return expired;}
static unsigned CanBridge_RecentWheelMask(uint32_t now){(void)now;return recent;}
static bool CanBridge_IsOpen(void){return opened;}
static bool Uart1_Write(const void *p,uint32_t n){
    assert(n<sizeof wire);
    memcpy(wire,p,n);wire[n]=0;return true;
}
#endif
#include "../Core/Src/ops_port.c"

static unsigned seq;
static unsigned mock_rpm;
static bool corrupt_frame;
static bool cold;
static int32_t enc[4];
static unsigned enc_mask;
static void position(unsigned id,int32_t count){
    uint32_t u=(uint32_t)(count<0?-(int64_t)count:count);
    uint8_t p[7]={0x36,count<0,(uint8_t)(u>>24),(uint8_t)(u>>16),(uint8_t)(u>>8),(uint8_t)u,0x6b};
    OpsPort_Position(id,p,tick);
}
static void feed(unsigned wheels){
    uint8_t f[38]={0xaa,0x55,2,1,30,(uint8_t)seq,(uint8_t)(seq>>8)};
    int32_t yaw=-178100+(int32_t)(cold?seq*6:seq/3);
    memcpy(f+15,&yaw,4);
    uint16_t crc=Ops_Crc16(f+2,33);
    f[35]=(uint8_t)crc;f[36]=(uint8_t)(crc>>8);f[37]=0xa5;
    if(corrupt_frame)f[35]^=1;
    for(unsigned j=0;j<10;j++){
        tick+=10;
        if(j==9){
            for(unsigned i=1;i<=wheels;i++){
                if(enc_mask&(1u<<(i-1)))position(i,enc[i-1]);
#ifdef TEST_OPS_PIPELINE
                CanBridge_ObserveWheelSpeed(i,(uint16_t)mock_rpm,false,tick);
#else
                OpsPort_Wheel(i,mock_rpm,tick);
#endif
            }
            for(unsigned i=0;i<sizeof f;i++){
                bytes[RING-D->NDTR]=f[i];
                if(!--D->NDTR)D->NDTR=RING;
            }
        }
        OpsPort_Service();
    }
    ++seq;
}
#ifndef TEST_OPS_PIPELINE
int main(int argc,char **argv){
    (void)argv;
    OpsView v;OpsPort_Init();
    assert(uart.CR1==(USART_CR1_RE|USART_CR1_UE) && uart.BRR==46);
    assert(stream.NDTR==2048 && stream.CR>>25==4 && stream.CR&DMA_SxCR_CIRC);
    for(int i=0;i<40;i++)feed(0);
    assert(OpsPort_Get(&v) && v.learning==OPS_IDLE);
    opened=1;
    for(int i=0;i<40;i++)feed(3);
    assert(OpsPort_Get(&v) && v.learning==OPS_NO);
    for(int i=0;i<40;i++)feed(4);
    assert(OpsPort_Get(&v) && v.learning==OPS_WHEELS_ZERO && v.frames==120 && !v.io);
    OpsPort_Print();assert(!strncmp(wire,"OP1,",4));
    assert(!OpsPort_DriveReady(tick));
    OpsPort_Reply(0xbeef);assert(!strncmp(wire,"OP2,BEEF,",9));
    if(argc>1)fputs(wire,stdout);
    assert(OpsPort_DriveReady(tick));
    recent=2;feed(4);assert(OpsPort_Get(&v) && !v.learning);
    assert(OpsPort_DriveReady(tick));
    OpsPort_Reply(0xbef0);feed(4);feed(4);
    assert(OpsPort_DriveReady(tick));
    OpsPort_Print();
    assert(OpsPort_DriveReady(tick+29));
    assert(!OpsPort_DriveReady(tick+30));
    OpsPort_Reply(0xbef1);assert(!OpsPort_DriveReady(tick));
    recent=0;
    for(int i=0;i<36;i++)feed(4);
    OpsPort_Reply(5);assert(OpsPort_DriveReady(tick));
    OpsPort_NewSession();
    assert(!OpsPort_DriveReady(tick));
    feed(4);OpsPort_Reply(6);assert(!OpsPort_DriveReady(tick));
    for(int i=0;i<35;i++)feed(4);
    OpsPort_Reply(7);assert(OpsPort_DriveReady(tick));
    recent=2;feed(4);OpsPort_Reply(8);feed(3);OpsPort_Reply(9);feed(3);OpsPort_Reply(10);
    assert(OpsPort_DriveReady(tick) && !OpsPort_DriveReady(tick+40));
    feed(4);
    recent=0;expired=2;feed(4);assert(rest(tick)==OPS_NO);
    expired=0;OpsPort_Wheel(2,1,tick);assert(rest(tick)==OPS_NO);
    OpsPort_Wheel(2,0,tick);assert(rest(tick)==OPS_WHEELS_ZERO);
    assert(rest(tick+240)==OPS_NO);
    dma.LISR=0x200;OpsPort_Service();dma.LISR=0;
    assert(!OpsPort_Get(&v) && v.io==1 && !v.learning);
    for(int i=0;i<36;i++)feed(4);
    assert(OpsPort_Get(&v) && v.epoch==2);
    uart.SR=8;OpsPort_Service();uart.SR=0;
    assert(!OpsPort_Get(&v) && v.io==2);
    tick+=18;OpsPort_Service();assert(!OpsPort_Get(&v) && v.io==3);
    stream.NDTR=RING-129;OpsPort_Service();assert(!OpsPort_Get(&v) && v.io==4);
    OpsPort_Init();cold=true;enc_mask=7;
    for(int i=0;i<180;i++)feed(4);
    assert(!OpsPort_Get(&v));
    enc_mask=15;
    for(int i=0;i<210;i++){enc[1]-=2;feed(4);}
    assert(!OpsPort_Get(&v));
    for(int i=0;i<90;i++)feed(4);
    OpsPort_NewSession();
    for(int i=0;i<100;i++)feed(4);
    OpsPort_Reply(11);assert(!OpsPort_DriveReady(tick));
    for(int i=0;i<65;i++)feed(4);
    OpsPort_Reply(12);assert(OpsPort_DriveReady(tick));
    assert(OpsPort_Get(&v) && v.learning==OPS_WHEELS_ZERO && v.bias_mdeg_s>59.f);
    if(argc==1)puts("PASS OPS PB11 model: DMA ring wrap, per-wheel rest, faults, recovery, OP1/OP2");
    return 0;
}

#endif /* TEST_OPS_PIPELINE */

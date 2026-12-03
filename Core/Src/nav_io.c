/* Hardware owned by this module, like the existing tjc6_screen driver.
 * No motor enable, speed, position, calibration or flash-write commands.
 * All estimator work is performed in the foreground, never inside an ISR.
 */
#include "nav_io.h"
#include "nav_config.h"
#include "nav_bus.h"
#include "can_bridge.h"
#include "uart_io.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define RX_DMA_N 128u
#define RX_Q_N 512u
#define CAN_Q_N 32u
#define IMU_ADDR (0x23u<<1)

NavState g_nav;
volatile NavOutput g_nav_output;
volatile NavImu g_nav_raw_imu;
volatile NavIoDiagnostics g_nav_diag;
static NavMicoParser parser;
static NavBusClear bus_clear;
static UART_HandleTypeDef flow_uart;
static DMA_HandleTypeDef flow_dma;
static I2C_HandleTypeDef imu_i2c;
static uint8_t rx_dma[RX_DMA_N]; /* normal SRAM, never CCM */
typedef struct {uint32_t ms;uint8_t b;} RxByte;
static volatile RxByte rx_q[RX_Q_N];
static volatile uint16_t rx_head,rx_tail;
static uint16_t dma_pos;
static volatile bool rx_overflow,uart_restart;
typedef struct {uint32_t ms;uint8_t wheel,data[7];} WheelFrame;
static volatile WheelFrame can_q[CAN_Q_N];
static volatile uint16_t can_head,can_tail;
static volatile bool can_overflow;
static uint8_t imu_buf[34];
static volatile bool imu_busy,imu_done,imu_error;
static bool flow_open,flow_seen,imu_open,imu_version_pending=true,was_can_open;
static uint32_t imu_started,next_imu,next_uart_retry,next_i2c_retry,last_step,last_poll;
static volatile uint32_t imu_finished;
static uint8_t poll_wheel;
static const uint8_t wheel_addr[4]={2,3,1,4};
/* Foreground-only diagnostics; Uart1_Write copies before the next command. */
static char diagnostic[620];

static bool due(uint32_t now,uint32_t at){return (int32_t)(now-at)>=0;}
static bool open_flow(void){
 HAL_NVIC_DisableIRQ(USART3_IRQn);HAL_NVIC_DisableIRQ(DMA1_Stream1_IRQn);
 if(flow_open){(void)HAL_UART_AbortReceive(&flow_uart);(void)HAL_DMA_DeInit(&flow_dma);(void)HAL_UART_DeInit(&flow_uart);}
 flow_open=false;
 __HAL_RCC_GPIOD_CLK_ENABLE();__HAL_RCC_USART3_CLK_ENABLE();__HAL_RCC_DMA1_CLK_ENABLE();
 GPIO_InitTypeDef g={0};g.Pin=GPIO_PIN_8|GPIO_PIN_9;g.Mode=GPIO_MODE_AF_PP;
 g.Pull=GPIO_PULLUP;g.Speed=GPIO_SPEED_FREQ_HIGH;g.Alternate=GPIO_AF7_USART3;HAL_GPIO_Init(GPIOD,&g);
 memset(&flow_uart,0,sizeof flow_uart);flow_uart.Instance=USART3;
 flow_uart.Init.BaudRate=115200;flow_uart.Init.WordLength=UART_WORDLENGTH_8B;
 flow_uart.Init.StopBits=UART_STOPBITS_1;flow_uart.Init.Parity=UART_PARITY_NONE;
 flow_uart.Init.Mode=UART_MODE_TX_RX;flow_uart.Init.HwFlowCtl=UART_HWCONTROL_NONE;
 flow_uart.Init.OverSampling=UART_OVERSAMPLING_16;
 if(HAL_UART_Init(&flow_uart)!=HAL_OK)return false;
 memset(&flow_dma,0,sizeof flow_dma);flow_dma.Instance=DMA1_Stream1;
 flow_dma.Init.Channel=DMA_CHANNEL_4;flow_dma.Init.Direction=DMA_PERIPH_TO_MEMORY;
 flow_dma.Init.PeriphInc=DMA_PINC_DISABLE;flow_dma.Init.MemInc=DMA_MINC_ENABLE;
 flow_dma.Init.PeriphDataAlignment=DMA_PDATAALIGN_BYTE;flow_dma.Init.MemDataAlignment=DMA_MDATAALIGN_BYTE;
 flow_dma.Init.Mode=DMA_CIRCULAR;flow_dma.Init.Priority=DMA_PRIORITY_LOW;flow_dma.Init.FIFOMode=DMA_FIFOMODE_DISABLE;
 if(HAL_DMA_Init(&flow_dma)!=HAL_OK)return false;
 __HAL_LINKDMA(&flow_uart,hdmarx,flow_dma);
 dma_pos=rx_head=rx_tail=0;rx_overflow=false;parser.used=0;
 g_nav.flow_valid=false;g_nav.have_flow=false;flow_seen=false;
 if(HAL_UARTEx_ReceiveToIdle_DMA(&flow_uart,rx_dma,RX_DMA_N)!=HAL_OK)return false;
 HAL_NVIC_SetPriority(USART3_IRQn,6,0);HAL_NVIC_SetPriority(DMA1_Stream1_IRQn,6,0);
 HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);HAL_NVIC_EnableIRQ(USART3_IRQn);flow_open=true;return true;
}
static bool open_imu(void){
 HAL_NVIC_DisableIRQ(I2C1_EV_IRQn);HAL_NVIC_DisableIRQ(I2C1_ER_IRQn);
 __HAL_RCC_GPIOB_CLK_ENABLE();__HAL_RCC_I2C1_CLK_ENABLE();
 if(imu_open)(void)HAL_I2C_DeInit(&imu_i2c);
 __HAL_RCC_I2C1_FORCE_RESET();__HAL_RCC_I2C1_RELEASE_RESET();imu_open=false;
 GPIO_InitTypeDef g={0};g.Pin=GPIO_PIN_6|GPIO_PIN_7;g.Mode=GPIO_MODE_AF_OD;
 g.Pull=GPIO_NOPULL;g.Speed=GPIO_SPEED_FREQ_HIGH;g.Alternate=GPIO_AF4_I2C1;HAL_GPIO_Init(GPIOB,&g);
 memset(&imu_i2c,0,sizeof imu_i2c);imu_i2c.Instance=I2C1;
 imu_i2c.Init.ClockSpeed=100000;imu_i2c.Init.DutyCycle=I2C_DUTYCYCLE_2;
 imu_i2c.Init.AddressingMode=I2C_ADDRESSINGMODE_7BIT;
 imu_i2c.Init.DualAddressMode=I2C_DUALADDRESS_DISABLE;imu_i2c.Init.GeneralCallMode=I2C_GENERALCALL_DISABLE;
 imu_i2c.Init.NoStretchMode=I2C_NOSTRETCH_DISABLE;
 if(HAL_I2C_Init(&imu_i2c)!=HAL_OK)return false;
 imu_busy=imu_done=imu_error=false;
 HAL_NVIC_SetPriority(I2C1_EV_IRQn,6,0);HAL_NVIC_SetPriority(I2C1_ER_IRQn,6,0);
 HAL_NVIC_EnableIRQ(I2C1_EV_IRQn);HAL_NVIC_EnableIRQ(I2C1_ER_IRQn);imu_open=true;return true;
}
static void recover_imu_bus(uint32_t now){
 if(bus_clear.status!=NAV_BUS_CLEARING){
  if(!due(now,next_i2c_retry))return;
  HAL_NVIC_DisableIRQ(I2C1_EV_IRQn);HAL_NVIC_DisableIRQ(I2C1_ER_IRQn);
  __HAL_I2C_DISABLE(&imu_i2c);
  HAL_GPIO_WritePin(GPIOB,GPIO_PIN_6|GPIO_PIN_7,GPIO_PIN_SET);
  GPIO_InitTypeDef g={0};g.Pin=GPIO_PIN_6|GPIO_PIN_7;g.Mode=GPIO_MODE_OUTPUT_OD;
  g.Pull=GPIO_NOPULL;g.Speed=GPIO_SPEED_FREQ_LOW;HAL_GPIO_Init(GPIOB,&g);
  Nav_BusBegin(&bus_clear,now);g_nav_diag.bus_clears++;
 }
 Nav_BusTick(&bus_clear,now,(GPIOB->IDR&GPIO_PIN_6)!=0,(GPIOB->IDR&GPIO_PIN_7)!=0);
 HAL_GPIO_WritePin(GPIOB,GPIO_PIN_6,bus_clear.scl_release?GPIO_PIN_SET:GPIO_PIN_RESET);
 HAL_GPIO_WritePin(GPIOB,GPIO_PIN_7,bus_clear.sda_release?GPIO_PIN_SET:GPIO_PIN_RESET);
 if(bus_clear.status==NAV_BUS_READY){next_i2c_retry=now+200;(void)open_imu();}
 else if(bus_clear.status==NAV_BUS_STUCK){g_nav_diag.bus_failures++;next_i2c_retry=now+250;}
}
void NavIo_Init(void){
 NavConfig c=Nav_ProjectConfig();Nav_Init(&g_nav,&c);
 memset((void*)&g_nav_diag,0,sizeof g_nav_diag);memset(&parser,0,sizeof parser);
 g_nav_diag.calibration_required=!Nav_ConfigValid(&c);
 can_head=can_tail=0;can_overflow=false;
 if(c.flow_enabled)(void)open_flow();
 else {HAL_NVIC_DisableIRQ(USART3_IRQn);HAL_NVIC_DisableIRQ(DMA1_Stream1_IRQn);}
 (void)open_imu();
 uint32_t now=HAL_GetTick();next_imu=now+100;next_uart_retry=next_i2c_retry=now+200;
 last_step=last_poll=now;g_nav_output=g_nav.out;
}
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *u,uint16_t size){
 if(!g_nav.cfg.flow_enabled||u!=&flow_uart||size>RX_DMA_N)return;
 /* HT/IDLE callbacks can be delayed relative to each other. A stale callback
  * Size must not rewind the consumer; sample the live hardware producer. */
 uint32_t remaining=__HAL_DMA_GET_COUNTER(&flow_dma);
 if(remaining>RX_DMA_N)return;
 uint16_t end=(uint16_t)((RX_DMA_N-remaining)%RX_DMA_N);uint32_t now=HAL_GetTick();
 while(dma_pos!=end){
  uint16_t n=(uint16_t)((rx_head+1)%RX_Q_N);
  if(n==rx_tail){g_nav_diag.uart_overruns++;rx_overflow=true;}
  else {rx_q[rx_head].b=rx_dma[dma_pos];rx_q[rx_head].ms=now;__DMB();rx_head=n;}
  dma_pos=(uint16_t)((dma_pos+1)%RX_DMA_N);
 }
}
void NavIo_UartError(UART_HandleTypeDef *u){if(u==&flow_uart){g_nav_diag.uart_errors++;uart_restart=true;}}
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *i){if(i==&imu_i2c){imu_finished=HAL_GetTick();__DMB();imu_done=true;}}
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *i){if(i==&imu_i2c){g_nav_diag.imu_errors++;imu_error=true;}}
void USART3_IRQHandler(void){HAL_UART_IRQHandler(&flow_uart);}
void DMA1_Stream1_IRQHandler(void){HAL_DMA_IRQHandler(&flow_dma);}
void I2C1_EV_IRQHandler(void){HAL_I2C_EV_IRQHandler(&imu_i2c);}
void I2C1_ER_IRQHandler(void){HAL_I2C_ER_IRQHandler(&imu_i2c);}

void NavIo_OnCanRx(uint32_t id,uint8_t ext,uint8_t rtr,uint8_t dlc,const uint8_t *d,uint32_t now){
 if(!ext||rtr||dlc!=7||(id&255u)||id>0xffffu||d[0]!=0x36||d[1]>1||d[6]!=0x6b)return;
 unsigned wheel;for(wheel=0;wheel<4;wheel++)if((id>>8)==wheel_addr[wheel])break;
 if(wheel==4)return;
 uint16_t n=(uint16_t)((can_head+1)%CAN_Q_N);
 if(n==can_tail){g_nav_diag.can_overruns++;can_overflow=true;return;}
 can_q[can_head].ms=now;can_q[can_head].wheel=(uint8_t)wheel;
 for(unsigned j=0;j<7;j++)can_q[can_head].data[j]=d[j];
 __DMB();can_head=n;
}
static void imu_service(uint32_t now){
 if(imu_error||(imu_busy&&!imu_done&&(uint32_t)(now-imu_started)>15u)){
  if(!imu_error)g_nav_diag.imu_timeouts++;
  HAL_NVIC_DisableIRQ(I2C1_EV_IRQn);HAL_NVIC_DisableIRQ(I2C1_ER_IRQn);
  __HAL_I2C_DISABLE(&imu_i2c);imu_busy=imu_done=imu_error=false;
  g_nav.attitude.valid=false;next_i2c_retry=now+100;imu_open=false;return;
 }
 if(!imu_open){recover_imu_bus(now);return;}
 if(imu_done){
  __DMB();imu_done=false;imu_busy=false;
  if(imu_version_pending){for(unsigned j=0;j<3;j++)g_nav_diag.imu_version[j]=imu_buf[j];imu_version_pending=false;}
  else {
   NavImu m;uint32_t t=imu_started+(imu_finished-imu_started)/2;
   if(Nav_DecodeImu(imu_buf,sizeof imu_buf,t,&m)){g_nav_raw_imu=m;Nav_PushImu(&g_nav,&m);g_nav_diag.imu_samples++;g_nav_diag.imu_last_ms=t;}
   else {g_nav_diag.imu_errors++;g_nav.attitude.valid=false;}
  }
 }
 if(imu_busy||!due(now,next_imu))return;
 next_imu=now+10;
 /* Avoid the HAL start routine's BUSY wait and never block on an unplugged bus. */
 if((GPIOB->IDR&(GPIO_PIN_6|GPIO_PIN_7))!=(GPIO_PIN_6|GPIO_PIN_7)||__HAL_I2C_GET_FLAG(&imu_i2c,I2C_FLAG_BUSY)){
  imu_error=true;return;
 }
 imu_started=now;imu_busy=true;
 HAL_StatusTypeDef status=HAL_I2C_Mem_Read_IT(&imu_i2c,IMU_ADDR,
   imu_version_pending?0x01:0x04,I2C_MEMADD_SIZE_8BIT,imu_buf,imu_version_pending?3:34);
 if(status!=HAL_OK){imu_busy=false;imu_error=true;g_nav_diag.imu_errors++;}
}
void NavIo_Service(void){
 uint32_t now=HAL_GetTick();
 if(g_nav.cfg.flow_enabled){
 if((uart_restart||!flow_open)&&due(now,next_uart_retry)){
  uart_restart=false;next_uart_retry=now+200;g_nav_diag.uart_restarts++;(void)open_flow();
 }
 if(rx_overflow){
  uint32_t key=__get_PRIMASK();__disable_irq();rx_tail=rx_head;rx_overflow=false;__set_PRIMASK(key);
  parser.used=0;g_nav.flow_valid=false;g_nav.have_flow=false;flow_seen=false;
 }
 unsigned budget=RX_Q_N;
 while(rx_tail!=rx_head&&budget--){
  RxByte b={rx_q[rx_tail].ms,rx_q[rx_tail].b};__DMB();rx_tail=(uint16_t)((rx_tail+1)%RX_Q_N);
  NavFlow f;if(Nav_MicoByte(&parser,b.b,b.ms,&f)){Nav_PushFlow(&g_nav,&f);flow_seen=true;}
 }
 }
 bool opened=CanBridge_IsOpen();
 if(can_overflow||opened!=was_can_open){
  uint32_t key=__get_PRIMASK();__disable_irq();can_tail=can_head;can_overflow=false;__set_PRIMASK(key);
  Nav_InvalidateWheels(&g_nav);was_can_open=opened;
 }
 unsigned budget=CAN_Q_N;
 while(can_tail!=can_head&&budget--){
  WheelFrame f;f.ms=can_q[can_tail].ms;f.wheel=can_q[can_tail].wheel;
  for(unsigned j=0;j<7;j++)f.data[j]=can_q[can_tail].data[j];
  __DMB();can_tail=(uint16_t)((can_tail+1)%CAN_Q_N);int64_t count;
  if(opened&&Nav_DecodeEncoder(f.data,7,&count))Nav_PushWheel(&g_nav,f.wheel,count,f.ms);
 }
 imu_service(now);
 if(NAV_READ_ONLY_POLL&&opened&&(uint32_t)(now-last_poll)>=10u){
  last_poll=now;unsigned i=poll_wheel;poll_wheel=(uint8_t)((poll_wheel+1)%4);
  if(!g_nav.wheels[i].baseline||(uint32_t)(now-g_nav.wheels[i].rx_ms)>60u)
   if(CanBridge_SendReadRequest(wheel_addr[i]))g_nav_diag.can_queries++;
 }
 now=HAL_GetTick(); /* Queued ISR samples may be newer than service-entry time. */
 if((uint32_t)(now-last_step)>=10u){last_step=now;Nav_Step(&g_nav,now);g_nav_output=g_nav.out;}
 g_nav_diag.flow_frames=parser.good;g_nav_diag.flow_bad_checksum=parser.bad_checksum;
 g_nav_diag.flow_duplicates=parser.duplicates;g_nav_diag.flow_restarts=parser.restarts;
}
static long scaled(float x,float scale){if(!isfinite(x))return 0;x=fmaxf(-2000000000.0f,fminf(2000000000.0f,x*scale));return (long)x;}
static long milli(float x){return scaled(x,1000.0f);}
void NavIo_PrintDiagnostics(void){
 char *b=diagnostic;NavOutput *o=&g_nav.out;uint32_t now=HAL_GetTick();
 int n=snprintf(b,sizeof diagnostic,"L flags=%lu x_mm=%ld y_mm=%ld yaw_mrad=%ld vx_mmps=%ld vy_mmps=%ld slip_mmps=%ld imu=%lu flow=%lu crc=%lu encjump=%lu imu_age=%lu flow_age=%lu cal=%lu\r",
  (unsigned long)o->flags,milli(o->x_m),milli(o->y_m),milli(o->yaw_rad),milli(o->vx_mps),milli(o->vy_mps),milli(o->slip_residual),
  (unsigned long)g_nav_diag.imu_samples,(unsigned long)parser.good,(unsigned long)parser.bad_checksum,
  (unsigned long)o->encoder_jumps,(unsigned long)(now-o->imu_rx_ms),(unsigned long)(now-o->flow_rx_ms),
  (unsigned long)g_nav_diag.calibration_required);
 if(n>0&&(unsigned)n<sizeof diagnostic)(void)Uart1_Write(b,(uint32_t)n);
}
void NavIo_ResetOrigin(void){
 NavConfig c=g_nav.cfg;Nav_Init(&g_nav,&c);g_nav_output=g_nav.out;
 g_nav_diag.calibration_required=!Nav_ConfigValid(&c);
}
void NavIo_PrintRaw(void){
 char *b=diagnostic;const NavFlow *f=&g_nav.flow;int64_t c[4];
 for(unsigned i=0;i<4;i++)c[i]=g_nav.wheels[i].counts;
 int n=snprintf(b,sizeof diagnostic,"L1 dist_mm=%lu fx=%d fy=%d q=%u tof=%u flow=%u lf=%c%lu rf=%c%lu lr=%c%lu rr=%c%lu roll_mrad=%ld pitch_mrad=%ld gyro_z_mradps=%ld uart_over=%lu can_over=%lu i2c_err=%lu\r",
  (unsigned long)f->distance_mm,(int)f->flow_x,(int)f->flow_y,(unsigned)f->quality,(unsigned)f->tof_status,(unsigned)f->flow_status,
  c[0]<0?'-':'+',(unsigned long)(c[0]<0?-c[0]:c[0]),c[1]<0?'-':'+',(unsigned long)(c[1]<0?-c[1]:c[1]),
  c[2]<0?'-':'+',(unsigned long)(c[2]<0?-c[2]:c[2]),c[3]<0?'-':'+',(unsigned long)(c[3]<0?-c[3]:c[3]),
  milli(g_nav.attitude.roll),milli(g_nav.attitude.pitch),milli(g_nav.attitude.gyro[2]),
  (unsigned long)g_nav_diag.uart_overruns,(unsigned long)g_nav_diag.can_overruns,(unsigned long)g_nav_diag.imu_errors);
 if(n>0&&(unsigned)n<sizeof diagnostic)(void)Uart1_Write(b,(uint32_t)n);
}
void NavIo_PrintSensors(void){
 char *b=diagnostic;uint32_t now=HAL_GetTick();NavImu m=g_nav_raw_imu;const NavFlow *f=&g_nav.flow;
 unsigned valid=g_nav_diag.imu_samples&&imu_open&&!imu_error&&(uint32_t)(now-m.sample_ms)<=100u;
 unsigned long count=g_nav.cfg.flow_enabled&&flow_seen&&flow_open&&!uart_restart&&!rx_overflow?(unsigned long)parser.good:0;
 int n=snprintf(b,sizeof diagnostic,
  "L2 t=%lu it=%lu iv=%u ax=%ld ay=%ld az=%ld gx=%ld gy=%ld gz=%ld qw=%ld qx=%ld qy=%ld qz=%ld ft=%lu fc=%lu d=%lu fx=%d fy=%d fq=%u tv=%u fv=%u fe=%u\r",
  (unsigned long)now,(unsigned long)m.sample_ms,valid,
  scaled(m.accel_g[0],1e6f),scaled(m.accel_g[1],1e6f),scaled(m.accel_g[2],1e6f),
  scaled(m.gyro_rad_s[0],1e6f),scaled(m.gyro_rad_s[1],1e6f),scaled(m.gyro_rad_s[2],1e6f),
  scaled(m.q[0],1e6f),scaled(m.q[1],1e6f),scaled(m.q[2],1e6f),scaled(m.q[3],1e6f),
  (unsigned long)f->sample_ms,count,(unsigned long)f->distance_mm,(int)f->flow_x,(int)f->flow_y,
  (unsigned)f->quality,(unsigned)f->tof_status,(unsigned)f->flow_status,(unsigned)g_nav.cfg.flow_enabled);
 if(n>0&&(unsigned)n<sizeof diagnostic)(void)Uart1_Write(b,(uint32_t)n);
}

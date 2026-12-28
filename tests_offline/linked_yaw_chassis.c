/* Host-only CAN1 side of the joint simulation. Feed back the frames the
 * real bridge actually submitted, never the unconstrained keyboard targets. */
#include <assert.h>
#include <math.h>
#define TEST_LINKED_PLANT
#define TEST_OPS_PIPELINE
#include "test_nav_can.c"
#include "../Core/Src/encoder_port.c"

static double actual[4], pos[4];
static int setpoint[4];
static unsigned frames;
static uint32_t sample_time;
static bool uneven, inertia, query_only;
static double visible[4], encoder[4];
/* Effective telemetry lag fitted from the archived F6 / 0x35 streams.
 * Use the same delay on simulated counts as a stress assumption only. */
static struct {double rpm[4], position[4];} history[90];
static unsigned cursor;

void Wheels_Inertia(void){inertia=true;}

void Wheels_Uneven(void){uneven=true;}

static void transmit(void){
 CanBridge_Service();
 for(unsigned i=0;i<sent;i++){
  CanFrame_t *f=&sent_frames[i];
  if(!f->ext||f->id<256||f->id>1024||(f->id&255u))continue;
  unsigned j=(f->id>>8)-1;
  if(f->data[0]==0xf6&&f->dlc==7){
   int speed=f->data[2]*256+f->data[3];
   assert(speed<=40);
   setpoint[j]=f->data[1]?-speed:speed;
   frames++;
  }else if(f->data[0]==0xfe)setpoint[j]=0;
 }
 sent=0;
}

/* Optional host-only polling model. After boot, the EN1 proof only sees
 * the measurements actually requested and delivered over simulated CAN1.
 * Code 0x3d injects a real 0x3c response with a driver stall flag. */
void Wheels_Feedback(unsigned address,unsigned code){
 if(!address){assert(!code);query_only=true;return;}
 assert(address<=4);
 unsigned i=address-1;
 if(code==0x3c||code==0x3d){
  const uint8_t status[4]={0x3c,3,code==0x3c?1:5,0x6b};
  EncoderPort_Observe(address,status,4,tick);
 }else if(code==0x36){
  int p=(int)lround(encoder[i]);unsigned mag=(unsigned)abs(p);
  const uint8_t position[7]={0x36,p<0,mag>>24,mag>>16,mag>>8,mag,0x6b};
  OpsPort_Position(address,position,tick);
 }else{
  assert(code==0x35);
  int rpm=(int)lround(visible[i]);
  const CanFrame_t f={.id=address<<8,.ext=1,.dlc=5,.received_ms=tick,
                      .data={0x35,rpm<0,0,(uint8_t)abs(rpm),0x6b}};
  Mechanism_OnCan(&f);
 }
}

void Wheels_Tick(uint32_t at){
 tick=at;
 for(unsigned i=0;i<4;i++){
  /* Model the wheel drive's velocity ramp, not tire/ground displacement. */
  /* Artificial asymmetry in CAN ID order (LR, LF, RF, RR). */
  static const double ramp[4]={.092,.104,.128,.140};
  double limit=uneven?ramp[i]:.12;
  double need=setpoint[i]*((uneven&&i==1)?.96:1.);
  if(inertia){
   /* Cross zero before ramping in the new direction. */
   if(need*actual[i]<0)need=0.;
   limit=fabs(need)>fabs(actual[i])?.055:.090;
  }
  actual[i]+=fmax(-limit,fmin(limit,need-actual[i]));
  pos[i]+=actual[i]*65536./60000.;
  visible[i]=inertia?history[cursor].rpm[i]:actual[i];
  encoder[i]=inertia?history[cursor].position[i]:pos[i];
  history[cursor].rpm[i]=actual[i];history[cursor].position[i]=pos[i];
  if(query_only||(uint32_t)(tick-sample_time)<80u)continue;
  Wheels_Feedback(i+1,0x3c);
  Wheels_Feedback(i+1,0x36);
  Wheels_Feedback(i+1,0x35);
 }
 cursor=(cursor+1)%90u;
 if((uint32_t)(tick-sample_time)>=80u)sample_time=tick;
 OpsPort_Service();
 transmit();
}

void Wheels_Init(uint32_t start){
 tick=start;sample_time=tick-80u;
 OpsPort_Init();CanBridge_Init();Slcan_Init();assert(CanBridge_Open());
}

const char *Wheels_Line(const char *s){
 command(s);transmit();
 reply[used]=0;
 for(unsigned i=0;i<used;i++){
  if(reply[i]=='\r'||reply[i]=='\n')reply[i]=' ';
  if(reply[i]=='\a')reply[i]='!';
 }
 return reply;
}

void Wheels_Read(void){
 printf(" %u %u %u",frames,(unsigned)OpsPort_DriveReady(tick),CanBridge_WheelTimeoutMask());
 for(unsigned i=0;i<4;i++)printf(" %d %ld",(int)lround(visible[i]),lround(encoder[i]));
}

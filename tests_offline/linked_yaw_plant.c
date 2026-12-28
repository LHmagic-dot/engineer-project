/* Virtual bench. Run in a separate process per session. Input is elapsed
 * milliseconds and one host command, '-' just samples. There is deliberately
 * no device, port selection, serial driver or flash operation here. */
#include <stdlib.h>
#include <math.h>
#include "replay_mechanism.c"
#ifdef TEST_YAW_REFERENCE
/* Only the app's new UBH dispatch hook is conditional on this switch.
 * The actual EN1 transport, port and K/L ramps are already compiled in. */
#undef RC_ENCODER_MANUAL
#define RC_ENCODER_MANUAL 0
#endif
#include "../Core/Src/mechanism_app.c"

void Wheels_Init(uint32_t start);
void Wheels_Uneven(void);
void Wheels_Inertia(void);
void Wheels_Feedback(unsigned address,unsigned code);
void Wheels_Tick(uint32_t at);
const char *Wheels_Line(const char *s);
void Wheels_Read(void);

typedef struct {double demand,v,p;} Model;
static Model joint[3]; /* J rad/s, K and L 0.1 rpm. Positions in rad and 0.1 deg. */
static unsigned bus_delay=2,param_delay=6;
static double friction=.005,lag_ms=15;
static int power,skip;
static unsigned frames2,fast_count;
static uint32_t registers[64];
static struct {CanFrame_t frame;uint32_t due;bool active;} replies[64];

static void queue_reply(CanFrame_t f,unsigned delay){
 for(unsigned i=0;i<64;i++)if(!replies[i].active){
  replies[i].frame=f;replies[i].due=now+delay;replies[i].active=true;return;
 }
 assert(!"simulated RX buffer full");
}

static uint32_t number_bits(float v){uint32_t u;memcpy(&u,&v,4);return u;}
static unsigned quantize(double x,double range,int n){
 assert(fabs(x)<range);
 return (unsigned)lround((x+range)*((1u<<n)-1)/(2*range));
}
#ifdef TEST_VEHICLE_TAIL
/* Sensor-injection study only. Reproduce the first ten 10 ms speed replies
 * after the first zero in flip55a, mirrored for the opposite direction.
 * Keep the simulated position model unchanged: do not count overrun as
 * progress. The K perturbation is synthetic and deliberately conservative. */
static const int vehicle_vel[10]={6105,11477,1221,7570,9035,10500,20268,45665,27106,4151};
static int vehicle_j_sign,vehicle_k_sign;
static uint32_t vehicle_j_zero,vehicle_k_zero;
#endif
static void motor_yaw(const CanFrame_t *f){
 if(f->id==0x7ff){
  CanFrame_t reply_frame=*f;reply_frame.id=RC_YAW_MASTER_ID;reply_frame.dlc=8;
  unsigned reg=f->data[3];assert(reg<64);
  if(f->data[2]==0x55)memcpy(&registers[reg],f->data+4,4);
  else assert(f->data[2]==0x33);
  memcpy(reply_frame.data+4,&registers[reg],4);
  queue_reply(reply_frame,param_delay);return;
 }
 assert(f->id==0x201);
 if(f->dlc==8){
  assert(f->data[7]==0xfc||f->data[7]==0xfd);
  power=f->data[7]==0xfc;
  joint[0].demand=0;
 }else{
  float v;
  assert(f->dlc==4);
  memcpy(&v,f->data,4);assert(isfinite(v)&&fabsf(v)<=.065001f);
#ifdef TEST_VEHICLE_TAIL
  if(power&&v==0&&joint[0].demand!=0){
   vehicle_j_sign=joint[0].demand<0?-1:1;
   vehicle_j_zero=now;
  }
#endif
  joint[0].demand=power?v:0;
 }
 double actual_velocity=joint[0].v;
#ifdef TEST_VEHICLE_TAIL
 unsigned index=(uint32_t)(now-vehicle_j_zero)/10u;
 if(power&&vehicle_j_sign&&!joint[0].demand&&index<10u)
  actual_velocity=vehicle_j_sign*vehicle_vel[index]*1e-6;
#endif
 unsigned p=quantize(joint[0].p,12.5,16),v=quantize(actual_velocity,1,12);
 CanFrame_t reply_frame={.id=RC_YAW_MASTER_ID,.dlc=8,.data={
  (uint8_t)(1+16*power),p>>8,p,v>>4,(v<<4)|8,0,30,30}};
 if(skip!=1)queue_reply(reply_frame,bus_delay);
}

static void motor_step(const CanFrame_t *f){
 unsigned id=f->id>>8;
 assert(id==5||id==6);
 Model *s=&joint[id-4];
 unsigned cmd=f->data[0];
 CanFrame_t ack={.ext=1,.id=f->id,.dlc=3,.data={cmd,2,0x6b}};
 if(cmd==0xf6||cmd==0xfe){
#ifdef TEST_VEHICLE_TAIL
  if(id==5&&cmd==0xfe&&s->demand){
   vehicle_k_sign=s->demand<0?-1:1;
   vehicle_k_zero=now; /* FE retries cannot restart the injected wait. */
  }
#endif
  s->demand=cmd==0xfe?0:(f->data[1]?-1:1)*(f->data[4]*256+f->data[5]);
  assert(fabs(s->demand)<=25);
 }else if(cmd==0x3c){
  ack.dlc=4;ack.data[1]=3;ack.data[2]=1;ack.data[3]=0x6b;
 }else if(cmd==0x35||cmd==0x36||cmd==0x27){
  int raw=cmd==0x35?(int)lround(s->v):cmd==0x36?(int)lround(s->p):0;
#ifdef TEST_VEHICLE_TAIL
  if(id==5&&cmd==0x35&&vehicle_k_sign&&!raw&&!s->demand&&
     (uint32_t)(now-vehicle_k_zero)<200u)raw=vehicle_k_sign;
#endif
  unsigned n=cmd==0x36?4:2;
  ack.dlc=(uint8_t)(n+3);ack.data[1]=raw<0;
  for(unsigned j=0;j<n;j++)ack.data[2+j]=(uint8_t)((unsigned)abs(raw)>>(8*(n-1-j)));
  ack.data[2+n]=0x6b;
 }else assert(!"unexpected stepper drive request");
 if(skip!=(int)id)queue_reply(ack,bus_delay);
}

static void flush_frames(void){
 for(unsigned i=0;i<sends;i++){
  CanFrame_t f=sent_frames[i];
  if(f.ext)motor_step(&f);else motor_yaw(&f);
  frames2++;
 }
 sends=0;
}

static void evolve(void){
 Model *j=&joint[0];
 double sign=j->demand<0?-1.:1.;
 double target=sign*fmax(0.,fabs(j->demand)-friction);
 j->v+=(target-j->v)*(1.-exp(-1./lag_ms));
 j->p+=.001*j->v;
 for(int i=1;i<=2;i++){
  Model *s=&joint[i];
  s->v+=fmax(-.5,fmin(.5,s->demand-s->v));
  s->p+=s->v*.006;
 }
}

static void millisecond(void){
 now++;
 evolve();finish_all_tx();
 for(unsigned i=0;i<64;i++)if(replies[i].active&&replies[i].due==now){
  assert(rx_head-rx_tail<31u);
  enqueue(replies[i].frame);replies[i].active=false;
 }
 Wheels_Tick(now);
 Mechanism_Service();flush_frames();
}

static void boot(uint32_t start){
 now=start;Wheels_Init(now);
 /* Start with the same prepared ID5/6 state as Enter completion. The J
  * parameter, proof, enable, run and hold sequence runs through real code. */
 registers[0x0a]=3;registers[0x14]=number_bits(10);registers[0]=number_bits(15);
 registers[0x3c]=number_bits(24);registers[0x15]=number_bits(12.5f);
 registers[0x16]=number_bits(1);registers[0x17]=number_bits(10);
 registers[3]=number_bits(.10f);registers[9]=2000;
 registers[0x19]=number_bits(.00744f);registers[0x1a]=number_bits(.002f);
 registers[0x1b]=number_bits(10);registers[0x1c]=number_bits(0);
 registers[0x1f]=number_bits(2);registers[0x20]=number_bits(40);
 registers[4]=number_bits(.01875f);registers[5]=number_bits(-.01875f);
 registers[6]=number_bits(6);
 Mechanism_Init();yaw_probe_seen=true;yaw_probe_at=now;
 diag_speed_valid=diag_pos_valid=step_prepared=step_seen=3;
 extend_open_verified=extend_x_verified=true;
 for(unsigned i=0;i<2;i++){
  step_at[i]=diag_pos_at[i]=diag_speed_at[i]=now;
  step_health[i]=3;step_status[i]=1;stationary_samples[i]=2;
 }
 for(unsigned i=0;i<240;i++)millisecond();
}

int main(int argc,char **argv){
 unsigned bus_override=0;
 if(argc!=6&&argc!=7)return 2;
 if(argc==7){
  if(!strcmp(argv[6],"uneven"))Wheels_Uneven();
  else if(!strcmp(argv[6],"inertia"))Wheels_Inertia();
  else if(!strncmp(argv[6],"vbus=",5)&&strlen(argv[6])==13&&
          strspn(argv[6]+5,"0123456789ABCDEF")==8)bus_override=1;
  else return 2;
 }
 bus_delay=(unsigned)atoi(argv[1]);param_delay=(unsigned)atoi(argv[2]);
 friction=atof(argv[3]);lag_ms=atof(argv[4]);
 assert(bus_delay>=1&&bus_delay<=15&&param_delay>=1&&param_delay<=12&&
        friction>=0&&friction<=.03&&lag_ms>0&&lag_ms<=100);
 boot((uint32_t)strtoul(argv[5],NULL,10));
 /* Host-only fault injection. Return the selected raw float through the
  * same CAN register reply as the default 24 V sample. */
 if(bus_override)registers[0x3c]=(uint32_t)strtoul(argv[6]+5,NULL,16);
 unsigned last=0,ms;
 char input[100];
 while(scanf("%u%90s",&ms,input)==2){
  assert(ms>=last&&ms-last<=2000);
  while(last<ms){
   millisecond();last++;
   if(yaw.state==DM_RUNNING&&yaw.run_at==now&&yaw.linked_reversal)fast_count++;
  }
  const char *out="";
  if(input[0]=='@'){
   assert(strlen(input)==4&&input[1]>='0'&&input[1]<='4'&&strspn(input+2,"0123456789ABCDEF")==2);
   Wheels_Feedback((unsigned)(input[1]-'0'),(unsigned)strtoul(input+2,NULL,16));
  }
  else if(input[0]=='#')skip=atoi(input+1);
  else if(input[0]!='-'){
   strcat(input,"\r");out=Wheels_Line(input);flush_frames();
  }
  printf("%u %u %u %u %u %u %u %u %u %u %u %d %d %d %u %u",
    ms,state.fault,parallel.fault,MP_Fault(),yaw.state,yaw.fault,parallel.active,
    (unsigned)MP_ReadyMask(now),(unsigned)MP_StoppedMask(now),frames2,fast_count,
    parallel.phase[0],parallel.phase[1],parallel.phase[2],power,parallel.armed);
  for(unsigned i=0;i<3;i++)printf(" %.8f %.8f %.8f",joint[i].demand,joint[i].v,joint[i].p);
  Wheels_Read();printf("|%s\n",out);fflush(stdout);
 }
 return 0;
}

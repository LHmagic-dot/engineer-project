/* Peripherals mocked, foreground manual qualification, SLCAN and CAN queues real. */
#define TEST_OPS_PIPELINE
#include "test_nav_can.c"
#include "../Core/Src/encoder_port.c"
static const char vector[]=
 "T000001007F60000140A006B\rT000002007F60000140A006B\r"
 "T000003007F60100140A006B\rT000004007F60100140A006B\r";
static void batch(unsigned rpm,unsigned offset,unsigned omit){
 for(unsigned a=1;a<=4;a++){
  if(!(omit==1&&a==3))CanBridge_ObserveWheelSpeed(a,rpm,a>2,tick);
  if(!(omit==2&&a==3)){
   crx_q[crx_head]=(CanFrame_t){.id=a<<8,.ext=1,.dlc=7,.received_ms=tick,
    .data={0x36,a>2,0,0,offset>>8,offset&255,0x6b}};
   crx_head=(crx_head+1)%CRX_N;
  }
  if(!(omit==3&&a==3)){
   crx_q[crx_head]=(CanFrame_t){.id=a<<8,.ext=1,.dlc=4,.received_ms=tick,
    .data={0x3c,3,omit==4&&a==3?5:1,0x6b}};
   crx_head=(crx_head+1)%CRX_N;
  }
 }
 command("");
}
static int enable_gate(void){
 tick=20;sent=0;blocked=false;OpsPort_Init();CanBridge_Init();Slcan_Init();
 command("O\r");check(CanBridge_IsOpen());
 CanFrame_t on={.id=0x200,.ext=1,.dlc=5,.data={0xf3,0xab,1,0,0x6b}};
 check(!CanBridge_Send(&on));
 batch(0,1,0);tick+=100;batch(0,1,0);
 check(!CanBridge_Send(&on));
 const uint8_t disabled[4]={0x3c,3,0,0x6b};
 EncoderPort_Observe(2,disabled,4,tick);
 command("PE1234\r");
 check(CanBridge_Send(&on)&&!OpsPort_DriveReady(tick));CanBridge_Service();
 tick+=100;batch(1,110,0);check(!CanBridge_Send(&on));
 tick+=100;batch(0,150,0);tick+=100;batch(0,150,0);check(!CanBridge_Send(&on));
 command("PE1235\r");check(CanBridge_Send(&on));CanBridge_Service();
 advance_tick=true;command("C\r");advance_tick=false;
 return 0;
}
static int exercise(unsigned cause){
 tick=UINT32_MAX-330;sent=0;blocked=false;OpsPort_Init();CanBridge_Init();Slcan_Init();
 command("L?\r");check(!strcmp(reply,"LENC1G\r"));
 command("O\r");check(CanBridge_IsOpen());
 command(vector);check(strstr(reply,"W,ENC"));
 batch(0,0,0);command("PE0001\r");check(!OpsPort_DriveReady(tick));
 tick+=100;batch(0,150,0);command("PE0002\r");check(!OpsPort_DriveReady(tick));
 tick+=100;batch(0,150,0);command("P20003\r");command("P?\r");check(!OpsPort_DriveReady(tick));
 blocked=true;command("PE0004\r");blocked=false;check(!OpsPort_DriveReady(tick));
 command("PE0005\r");check(OpsPort_DriveReady(tick)&&!strncmp(reply,"EN1,0005,",9));
 char *comma=strrchr(reply,',');check(comma&&strtoul(comma+1,0,16)==Ops_Crc16((const uint8_t*)reply,(unsigned)(comma-reply)));
 command("T000001007F60000790A006B\rT000002007F600000800006B\r");
 CanBridge_Service();check(!sent); /* 121 rpm and acc=0 */
 command(vector);CanBridge_Service();check(sent==4&&!CanBridge_OpsTrip());
 for(unsigned k=1;k<=20;k++){
  tick+=100;OpsPort_Service();
  batch(20,k*2100,cause);
  if(cause==5)command("P?\r");
  else if(cause==6)command("PE0005\r");
  else if(cause==7){blocked=true;command("PE0008\r");blocked=false;}
  else if(cause==8){
   crx_q[crx_head]=(CanFrame_t){.id=0x300,.ext=1,.dlc=3,.received_ms=tick,.data={0xf6,0xe2,0x6b}};
   crx_head=(crx_head+1)%CRX_N;command("");
  }else{
   char query[12];snprintf(query,sizeof query,"PE%04X\r",5+k);command(query);
  }
  CanBridge_Service();
  if(CanBridge_OpsTrip())break;
  command(vector);CanBridge_Service();
 }
 if(!cause){check(!CanBridge_OpsTrip()&&sent==84);return 0;}
 check(CanBridge_OpsTrip()&&CanBridge_WheelTimeoutMask()==0x1e);
 for(unsigned i=sent-4;i<sent;i++)check(sent_frames[i].data[0]==0xfe);
 unsigned n=sent;
 command("");check(strstr(reply,"W,ENC_LOCK"));
 batch(0,0,0);tick+=100;batch(0,0,0);command("PE9999\r");command(vector);CanBridge_Service();check(sent==n);
 advance_tick=true;command("C\rS6\rO\r");advance_tick=false;
 check(!CanBridge_OpsTrip()&&!OpsPort_DriveReady(tick));
 return 0;
}
int main(void){
 check(!enable_gate());
 for(unsigned c=0;c<=8;c++)check(!exercise(c));
 puts("PASS EN1: boot, wrap, drift, CRC, live vectors, 8 failure modes, brake and reconnect");
 return 0;
}

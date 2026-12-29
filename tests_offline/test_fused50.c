/* The integration fixture exercises the production CAN/serial path with fake registers only. */
#define main original_encoder_test
#include "test_encoder_pipeline.c"
#undef main
#include "test_ops_port.c"
#undef OpsPort_Init
#undef OpsPort_Wheel
#undef OpsPort_NewSession
#undef OpsPort_Service
#undef OpsPort_Print
#undef OpsPort_Get
#undef OpsPort_Position
#undef OpsPort_Reply
#undef OpsPort_DriveReady
static void sample50(unsigned fault){
 uint8_t f[38]={0xaa,0x55,2,1,30,(uint8_t)seq,(uint8_t)(seq>>8)};
 ++seq;
 uint16_t crc=Ops_Crc16(f+2,33);
 f[35]=(uint8_t)crc;f[36]=crc>>8;f[37]=0xa5;
 if(fault==1)f[35]^=1;
 for(unsigned i=0;i<2;i++){
  tick+=10;
  if(i&&fault!=2){
   for(unsigned k=0;k<sizeof f;k++){
    bytes[RING-D->NDTR]=f[k];
    if(!--D->NDTR)D->NDTR=RING;
   }
  }
  OpsPort_Service(); CanBridge_Service();
 }
}
static int run50(unsigned fault){
 tick=UINT32_MAX-1600u;seq=65520;sent=0;blocked=false;
 OpsPort_Init();CanBridge_Init();Slcan_Init();
 command("L3\r");check(!strcmp(reply,"LENC1OPS50\r"));
 command("O\rLG\r");check(strstr(reply,"LG,OK")&&bound_ops);
 batch(0,0,0);command("PE0001\r");check(!OpsPort_DriveReady(tick));
 for(unsigned i=1;i<=180;i++){
  sample50(0);
  if(i%5==0){
   batch(0,0,0);
   char msg[32];snprintf(msg,sizeof msg,"P2%04X\rPE%04X\r",i,i);
   command(msg);
  }
 }
 check(state.view.learning==2&&OpsPort_DriveReady(tick));
 command("LG\r");check(strstr(reply,"LG,NO")&&bound_ops);
 command(vector);CanBridge_Service();check(sent==4);
 if(fault==3)seq++;
 for(unsigned i=1;i<=12&&!CanBridge_OpsTrip();i++){
  sample50(fault);
  if(i%5==0&&!CanBridge_OpsTrip()){
   batch(10,50*i,0);
   char msg[32];snprintf(msg,sizeof msg,"PE%04X\r",180+i);
   command(msg);
  }
 }
 check(CanBridge_OpsTrip()&&sent==8);
 for(unsigned i=4;i<8;i++)check(sent_frames[i].data[0]==0xfe);
 command("PE0110\rP20110\r");check(!OpsPort_DriveReady(tick));
 advance_tick=true;command("C\r");advance_tick=false;
 return 0;
}
int main(void){
 (void)feed;
 for(unsigned i=1;i<=4;i++)check(!run50(i));
 puts("PASS EN1 + OPS50: wrap, bad CRC, stale telemetry, lost seq, host OPS poll loss, four FE stops");
 return 0;
}

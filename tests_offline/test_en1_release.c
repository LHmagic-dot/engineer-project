/* The optional EN1 release hint may only remove targets. It is not a UV,
 * a jog lease or a licence to accept the next direction without an ACK. */
#define main other_protocol_entry
#include "test_mechanism_app.c"
#undef main

static void begin(const char *mode){
 Mechanism_Init();linked_can=true;token=0;clock_ms=0xfffffff0u;
 wheel_stop_pending=false;fault_handled=false;output_effort=0;output_calls=0;
 command(mode);assert(parallel.armed&&token==1);
 command("UV00000001FFFF+028A+0082-0082");assert(strstr(reply,"UK,V,00000001,FFFF"));
 for(unsigned i=0;i<39;i++){clock_ms++;Mechanism_Service();}
 assert(parallel.active==7&&output_effort==650);
}
int main(void){
 for(unsigned m=1;m<=7;m++){
  begin("UBH");char hint[24];snprintf(hint,sizeof hint,"USM00000001FFFF%X%X",m,m^15u);
  uint32_t at=parallel.last_command;unsigned t=output_calls;
  command(hint);assert(!strcmp(reply,"USM,ok=1\r"));
  assert(parallel.armed&&parallel.sequence==65535&&parallel.last_command==at);
  assert(parallel.target[0]==(m&1?0:650)&&parallel.target[1]==(m&2?0:130)&&parallel.target[2]==(m&4?0:-130));
  assert(output_calls==t+(m&1u));if(m&1u)assert(!output_effort&&parallel.phase[0]==2);
  stopped_mask=0;command("U?");stopped_mask=7;
  assert(strstr(reply,",vp=1,sr=1,js=0,zw="));
  assert(strstr(reply,(m&1u)?",zw=1\r":",zw=0\r")&&strlen(reply)<240);
  command(hint);assert(parallel.armed&&parallel.sequence==65535&&parallel.last_command==at);
  command("UV000000010000-028A-0082+0082");assert(parallel.armed&&parallel.sequence==0);
  command(hint);assert(!parallel.armed&&strstr(reply,"ok=0")); /* previous sequence */
 }
 const char *bad[]={"USM00000001FFFF0F","USM00000001FFFF87","USM00000001FFFF77",
                    "USM00000002FFFF78","USM00000001FFFE78","USM00000001FFFF7","USM00000001FFFF7Z"};
 for(unsigned i=0;i<sizeof bad/sizeof bad[0];i++){
  begin("UBH");command(bad[i]);assert(!parallel.armed&&strstr(reply,"ok=0"));
 }
 begin("UBD");command("USM00000001FFFF78");assert(!parallel.armed&&strstr(reply,"ok=0"));
 begin("UBH");uint32_t at=parallel.last_command;
 for(unsigned i=40;i<150;i++){clock_ms=at+i;command("USM00000001FFFF78");assert(parallel.armed&&parallel.last_command==at);}
 clock_ms=at+150;command("USM00000001FFFF78");
 assert(!parallel.armed&&state.fault&&parallel.fault_reason==PV_COMMAND_TIMEOUT);
 puts("PASS EN1 release-only masks 1..7, sequence wrap, invalid frames, no lease renewal across tick wrap");
 return 0;
}

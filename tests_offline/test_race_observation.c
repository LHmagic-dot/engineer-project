/* Verify the bench observation path cannot claim ownership or refresh motion. */
#define main unrelated_protocol_main
#include "test_mechanism_app.c"
#undef main
int main(void){
 Mechanism_Init();
 clock_ms=0xfffffffeu;
 unsigned calls=diagnostics_calls;
 command("UO?123A");
 assert(diagnostics_calls==calls+1);
 assert(strstr(reply,"UO,123A,4294967294,1,1,2,0,-37,1234,0,0,0,0,0,1,9876543,4321,7,1,-1234,567,777,")==reply);
 char *crc=strrchr(reply,',');
 assert(crc&&strlen(crc)==6&&crc[5]=='\r');
 uint32_t received;
 assert(hex(crc+1,4,&received)&&received==Ops_Crc16((const uint8_t*)reply,(unsigned)(crc-reply)));
 assert(!output_calls&&!wheel_stops&&!hard_resets&&!mode_calls&&!enabled_axis&&!state.armed&&!parallel.armed);
 command("UO?123");command("UO?00000");command("UO?00XY");
 assert(!strcmp(reply,"UO,ERR\r")&&diagnostics_calls==calls+1&&!mode_calls);
 /* A read cannot call Mechanism_Service, overwrite an arm token or revive an expired command. */
 parallel.armed=true;parallel.last_command=12;parallel.sequence=65535;token=9;clock_ms=600;
 command("UO?0000");
 assert(parallel.armed&&parallel.last_command==12&&parallel.sequence==65535&&token==9);
 assert(!output_calls&&!wheel_stops&&!mode_calls);
 command("UO?FFFF");assert(strstr(reply,"UO,FFFF,600,1,")==reply);
 parallel.armed=false;command("UO2");assert(mode_calls==1);
 puts("PASS compact observation: CRC, invalid query, preserved UO2, no actuator writes or renewal");
 return 0;
}

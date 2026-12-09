#define main low_protocol_main
#include "test_mechanism_app.c"
#undef main
int main(void){
 Mechanism_Init();command("U?");assert(strstr(reply,"ymax=5000"));
 command("UA");assert(!state.armed&&strstr(reply,"ok=0"));command("UB");assert(!parallel.armed&&strstr(reply,"ok=0"));
 command("UW00FA");assert(strstr(reply,"UW,ok=0"));
 command("UW0271");assert(strstr(reply,"UW,ok=1,run=625"));command("UAW");assert(state.armed&&trial_session_run==625);
 {char h[32];snprintf(h,sizeof h,"UH%08lX00010+1388",(unsigned long)token);command(h);assert(state.armed&&output_effort==5000);}
 command("US");trial_pending=625;command("UAW");assert(state.armed);
 {char h[32];snprintf(h,sizeof h,"UH%08lX00010+1389",(unsigned long)token);command(h);assert(!state.armed&&strstr(reply,"ok=0"));}
 trial_pending=625;command("UAW");assert(state.armed);
 {char h[32];snprintf(h,sizeof h,"UH%08lX00011+1388",(unsigned long)token);command(h);assert(!state.armed&&strstr(reply,"ok=0"));}
 puts("PASS high profile: explicit capability, trial-only arm, yaw5000, other axes unchanged, overflow rejected");return 0;
}

/* Real CAN2 adapter, two simulated X drives, zero actual I/O. */
#define TEST_DEPLOYED_CONFIG
#define main port_other_cases
#include "test_mechanism_port.c"
#undef main
int main(void){
 MP_Init();shipping_feedback=true;MP_SetParallelMonitor(true);
 for(unsigned j=0;j<300;j++)poll_once(now+1u);
 unsigned worst=0,worst_age=0,least=500;
 for(unsigned phase=0;phase<120;phase++){
  for(unsigned j=0;j<phase%23;j++)poll_once(now+1u);
  finish_all_tx();
  uint32_t start=now;
  assert(MP_Output(0,MR_LIFT,0));
  unsigned gap=phase%3u==0?0u:phase%3u==1?13u:39u;
  for(unsigned j=0;j<gap;j++)poll_once(now+1u);
  finish_all_tx();
  assert(MP_Output(0,MR_EXTEND,0));
  uint32_t first[2]={0,0};unsigned finished=0;
  while(step_stopping && (uint32_t)(now-start)<400u){
   poll_once(now+1);
   assert(!MP_Fault());
   for(unsigned i=0;i<2;i++){
    unsigned elapsed=now-start-(i?gap:0);
    if(zero_samples[i] && !first[i]){
     first[i]=now;
     assert(elapsed>=100);
    }
    if(!(finished&(1u<<i)) && !(step_stopping&(1u<<i))){
     assert(zero_samples[i]==2 && first[i] && now-first[i]>=40u);
     finished|=1u<<i;
     if(elapsed>worst)worst=elapsed;
     if(elapsed<least)least=elapsed;
    }
    if(now-step_at[i]>worst_age)worst_age=now-step_at[i];
    if(now-diag_pos_at[i]>worst_age)worst_age=now-diag_pos_at[i];
   }
  }
  assert(finished==3&&!step_stopping);
  sends=0;
 }
 printf("EN1 paired CAN2 proof range=%u..%ums max status/position age=%ums\n",least,worst,worst_age);
 assert(least>=140 && worst_age<185);
 if(worst>200)return 1;
 shipping_feedback=false;
 finish_all_tx();
 assert(MP_Output(0,MR_LIFT,0));
 for(unsigned j=0;j<330;j++)poll_once(now+1);
 assert((step_stopping&1) && !zero_samples[0]);
 puts("PASS two post-stop samples at least 40ms apart and no release on lost replies");
 return 0;
}


#include "velocity_reference.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
static unsigned checks,failures;
#define CHECK(x) do{checks++;if(!(x)){failures++;printf("FAIL %d: %s\n",__LINE__,#x);}}while(0)
int main(void){
 VR_State f={0};VR_Output o;
 CHECK(VR_Advance(&f,.5f,160,.08f,&o));CHECK(fabsf(o.velocity-.16166179f)<1e-6f);
 CHECK(fabsf(o.acceleration-1.691691f)<2e-5f);CHECK(fabsf(o.displacement-.008720702f)<1e-7f);
 for(unsigned sign=0;sign<2;sign++){
  f=(VR_State){0};float last=0;double distance=0;
  for(unsigned t=0;t<2000;t++){
   CHECK(VR_Advance(&f,sign?-.5f:.5f,1,.08f,&o));
   CHECK(fabsf(o.velocity)<=.500001f&&fabsf(o.acceleration)<1.692f&&fabsf(o.jerk)<18.02f);
   CHECK(sign?o.velocity<=last+1e-7f:o.velocity>=last-1e-7f);last=o.velocity;distance+=o.displacement;
  }
  CHECK(fabs(fabs(distance)-.88)<1e-5);VR_State start=f;double projected;
  CHECK(VR_Advance(&f,0,880,.08f,&o));projected=o.displacement;
  CHECK(fabsf(o.velocity)<.000607f&&fabsf(o.acceleration)<.0064f);
  f=start;double integrated=0;
  for(unsigned i=0;i<88;i++){CHECK(VR_Advance(&f,0,10,.08f,&o));integrated+=o.displacement;}
  CHECK(fabs(integrated-projected)<1e-7);
 }
 f=(VR_State){0};VR_State before=f;
 CHECK(!VR_Advance(NULL,0,10,.08f,&o));CHECK(!VR_Advance(&f,NAN,10,.08f,&o));
 CHECK(!VR_Advance(&f,0,2001,.08f,&o));CHECK(!VR_Advance(&f,0,10,0,&o));
 CHECK(f.x1==before.x1&&f.x2==before.x2&&f.x3==before.x3);
 printf("VELOCITY REF %u checks, %u failures\n",checks,failures);return failures?EXIT_FAILURE:EXIT_SUCCESS;
}

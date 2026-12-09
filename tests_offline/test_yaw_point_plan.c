#include "yaw_point_plan.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
static unsigned checks,failures;
#define CHECK(x) do{checks++;if(!(x)){failures++;printf("FAIL %d: %s\n",__LINE__,#x);}}while(0)
int main(void){
 YP_Plan p;YP_Sample s;
 CHECK(!YP_Create(NULL,.2f,.5f,1.875f,20));
 const float bad[]={0,-1,NAN,INFINITY};
 for(unsigned i=0;i<4;i++){
  CHECK(!YP_Create(&p,.2f,bad[i],1.875f,20));
  CHECK(!YP_Create(&p,.2f,.5f,bad[i],20));
  CHECK(!YP_Create(&p,.2f,.5f,1.875f,bad[i]));
 }
 CHECK(!YP_Create(&p,NAN,.5f,1.875f,20));
 CHECK(!YP_Create(&p,INFINITY,.5f,1.875f,20));
 CHECK(!YP_Create(&p,1e30f,.5f,1.875f,20));
 /* Independent dominant-constraint cases, beyond the short jerk-limited grid. */
 CHECK(YP_Create(&p,.2f,.01f,100,100)&&p.duration_ms==37501);
 CHECK(YP_Evaluate(&p,p.duration_ms/2,&s)&&fabsf(s.velocity-.01f)<1e-6f);
 CHECK(YP_Create(&p,.2f,100,.01f,100)&&p.duration_ms==10746);
 CHECK(YP_Evaluate(&p,2271,&s)&&fabsf(s.acceleration-.01f)<2e-6f);
 CHECK(YP_Create(&p,0,.5f,1.875f,20));CHECK(p.duration_ms==0);
 CHECK(YP_Evaluate(&p,0,&s)&&s.position==0&&s.velocity==0&&s.acceleration==0&&s.jerk==0);
 for(unsigned sign=0;sign<2;sign++)for(unsigned d=1;d<=25;d++){
  float delta=(sign?-1.0f:1.0f)*(float)d*.01f,previous=0;
  CHECK(YP_Create(&p,delta,.5f,1.875f,20));
  if(d==20)CHECK(p.duration_ms==844);
  for(uint32_t t=0;t<=p.duration_ms+1;t++){
   CHECK(YP_Evaluate(&p,t,&s));
   CHECK(isfinite(s.position)&&fabsf(s.velocity)<=.500001f&&fabsf(s.acceleration)<=1.87501f&&fabsf(s.jerk)<=20.0001f);
   CHECK(sign?s.position<=previous+1e-7f:s.position>=previous-1e-7f);previous=s.position;
   if(t>=p.duration_ms)CHECK(s.position==delta&&s.velocity==0&&s.acceleration==0&&s.jerk==0);
  }
  CHECK(YP_Evaluate(&p,UINT32_MAX,&s)&&s.position==delta&&s.velocity==0);
 }
 CHECK(!YP_Evaluate(NULL,0,&s));CHECK(!YP_Evaluate(&p,0,NULL));
 p.duration_ms=0;p.delta=NAN;CHECK(!YP_Evaluate(&p,0,&s));
 printf("%u checks, %u failures\n",checks,failures);return failures?EXIT_FAILURE:EXIT_SUCCESS;
}

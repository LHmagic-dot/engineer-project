#include "yaw_point_plan.h"
#include <math.h>
#include <stddef.h>
bool YP_Create(YP_Plan *p,float delta,float v,float a,float j){
 if(!p||!isfinite(delta)||!isfinite(v)||!isfinite(a)||!isfinite(j)||v<=0||a<=0||j<=0)return false;
 double d=fabs((double)delta);
 double seconds=fmax(1.875*d/v,fmax(sqrt((10.0/sqrt(3.0))*d/a),cbrt(60.0*d/j)));
 double ms=ceil(seconds*1000.0);
 if(!isfinite(ms)||ms>UINT32_MAX)return false;
 *p=(YP_Plan){delta,(uint32_t)ms};return true;
}
bool YP_Evaluate(const YP_Plan *p,uint32_t elapsed,YP_Sample *s){
 if(!p||!s||!isfinite(p->delta)||(p->duration_ms==0&&p->delta!=0))return false;
 if(elapsed>=p->duration_ms){*s=(YP_Sample){.position=p->delta};return true;}
 double t=p->duration_ms*.001,u=(double)elapsed/p->duration_ms;
 double u2=u*u,u3=u2*u,d=p->delta;
 *s=(YP_Sample){
  .position=(float)(d*u3*(10+u*(-15+6*u))),
  .velocity=(float)(d*30*u2*(1-u)*(1-u)/t),
  .acceleration=(float)(d*60*u*(1-u)*(1-2*u)/(t*t)),
  .jerk=(float)(d*60*(1-6*u+6*u2)/(t*t*t))};
 return true;
}

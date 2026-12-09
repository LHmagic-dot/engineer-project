#include "velocity_reference.h"
#include <math.h>
bool VR_Advance(VR_State *s,float target,uint32_t ms,float tau,VR_Output *out){
 if(!s||!out||!isfinite(target)||!isfinite(tau)||tau<.01f||tau>10||ms>2000||
    !isfinite(s->x1)||!isfinite(s->x2)||!isfinite(s->x3))return false;
 double q=(double)ms*.001/tau,e=exp(-q),a=(double)s->x1-target,b=(double)s->x2-target,c=(double)s->x3-target;
 double first=target+a*e,second=target+(b+a*q)*e,third=target+(c+b*q+.5*a*q*q)*e;
 double integral=target*(double)ms*.001+tau*(c*(1-e)+b*(1-(1+q)*e)+a*(1-(1+q+.5*q*q)*e));
 if(!isfinite(first)||!isfinite(second)||!isfinite(third)||!isfinite(integral))return false;
 VR_Output candidate={(float)third,(float)((second-third)/tau),(float)((first-2*second+third)/(tau*tau)),(float)integral};
 if(!isfinite(candidate.velocity)||!isfinite(candidate.acceleration)||!isfinite(candidate.jerk)||!isfinite(candidate.displacement))return false;
 *s=(VR_State){(float)first,(float)second,(float)third};*out=candidate;
 return true;
}

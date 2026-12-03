#include "nav_core.h"
#include <math.h>
#include <string.h>

#define PI_F 3.14159265358979323846f
static uint32_t le32(const uint8_t *p){return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);}
static int16_t le16(const uint8_t *p){uint16_t u=(uint16_t)p[0]|((uint16_t)p[1]<<8);return u<32768u?(int16_t)u:(int16_t)((int32_t)u-65536);}
static float lefloat(const uint8_t *p){uint32_t u=le32(p);float f;memcpy(&f,&u,4);return f;}
static float wrap(float a){return atan2f(sinf(a),cosf(a));}
static uint32_t separation(uint32_t a,uint32_t b){int32_t d=(int32_t)(a-b);return d<0?(uint32_t)(-(int64_t)d):(uint32_t)d;}
static bool fresh(uint32_t now,uint32_t then,uint32_t limit){return (uint32_t)(now-then)<=limit;}
static void drop(NavMicoParser *p){memmove(p->bytes,p->bytes+1,--p->used);}

bool Nav_MicoByte(NavMicoParser *p,uint8_t b,uint32_t now,NavFlow *f){
 if(p->used && (uint32_t)(now-p->last_rx_ms)>50u)p->used=0;
 p->last_rx_ms=now;
 p->bytes[p->used++]=b;
 while(p->used){
  if(p->bytes[0]!=0xef){drop(p);continue;}
  if(p->used<6)return false;
  if(p->bytes[1]!=0x0f || p->bytes[2]!=0 || p->bytes[3]!=0x51 || p->bytes[5]!=20){p->bad_header++;drop(p);continue;}
  if(p->used<27)return false;
  uint8_t sum=0;for(unsigned i=0;i<26;i++)sum=(uint8_t)(sum+p->bytes[i]);
  if(sum!=p->bytes[26]){p->bad_checksum++;drop(p);continue;}
  const uint8_t *d=p->bytes+6;uint32_t t=le32(d);p->used=0;
  if(p->have_time && t==p->last_device_ms){p->duplicates++;return false;}
  bool restart=p->have_time && (uint32_t)(t-p->last_device_ms)>0x80000000u;
  if(restart)p->restarts++;
  *f=(NavFlow){.device_ms=t,.sample_ms=now,.distance_mm=le32(d+4),
   .strength=d[8],.precision=d[9],.tof_status=d[10],.flow_x=le16(d+12),
   .flow_y=le16(d+14),.quality=d[16],.flow_status=d[17],.seq=p->bytes[4],.restarted=restart};
  p->have_time=true;p->last_device_ms=t;p->good++;return true;
 }
 return false;
}
bool Nav_DecodeEncoder(const uint8_t *p,size_t n,int64_t *out){
 if(n!=7 || p[0]!=0x36 || p[1]>1 || p[6]!=0x6b)return false;
 uint32_t u=((uint32_t)p[2]<<24)|((uint32_t)p[3]<<16)|((uint32_t)p[4]<<8)|p[5];
 *out=p[1]?-(int64_t)u:(int64_t)u;return true;
}
bool Nav_DecodeImu(const uint8_t *p,size_t n,uint32_t now,NavImu *out){
 if(n!=34)return false;
 NavImu s={.sample_ms=now};float norm=0;
 for(unsigned i=0;i<3;i++){
  s.accel_g[i]=(float)le16(p+2*i)*(16.0f/32767.0f);
  s.gyro_rad_s[i]=(float)le16(p+6+2*i)*(2000.0f/32767.0f)*(PI_F/180.0f);
 }
 for(unsigned i=0;i<4;i++){s.q[i]=lefloat(p+18+4*i);if(!isfinite(s.q[i]))return false;norm+=s.q[i]*s.q[i];}
 if(norm<0.8f || norm>1.2f)return false;
 norm=sqrtf(norm);for(unsigned i=0;i<4;i++)s.q[i]/=norm;
 *out=s;return true;
}
void Nav_DefaultConfig(NavConfig *c){
 memset(c,0,sizeof *c);c->flow_enabled=true;c->gear_ratio=1;c->counts_per_rev=65536;
 c->wheel_sign[0]=1;c->wheel_sign[1]=-1;c->wheel_sign[2]=1;c->wheel_sign[3]=-1;
 c->lateral_sign=1;c->imu_to_body[0]=c->imu_to_body[4]=c->imu_to_body[8]=1;
 c->flow_to_body[0]=c->flow_to_body[3]=1;
 c->min_height_m=0.08f;c->max_height_m=1.0f;c->max_speed_mps=3.0f;
 c->max_tilt_rad=0.15f;c->max_tilt_rate=0.15f;c->max_yaw_rate=1.5f;
 c->slip_threshold_mps=0.15f;c->slip_yaw_rad_s=0.5f;
 c->flow_weight=0.8f;c->yaw_correction=0.02f;
 c->imu_age_ms=50;c->motion_age_ms=150;c->sync_ms=60;
 c->min_quality=30;c->slip_on_frames=3;c->slip_off_frames=10;
}
bool Nav_ConfigValid(const NavConfig *c){
 if(!c->calibrated || !isfinite(c->radius_m) || c->radius_m<=0 ||
    !isfinite(c->half_length_m)||c->half_length_m<=0 || !isfinite(c->half_width_m)||c->half_width_m<=0 ||
    !isfinite(c->gear_ratio)||c->gear_ratio<=0 || !isfinite(c->counts_per_rev)||c->counts_per_rev<=0)return false;
 for(unsigned i=0;i<4;i++)if(c->wheel_sign[i]!=1 && c->wheel_sign[i]!=-1)return false;
 if(c->lateral_sign!=1 && c->lateral_sign!=-1)return false;
 for(unsigned i=0;i<3;i++)for(unsigned j=0;j<3;j++){
  float d=0;for(unsigned k=0;k<3;k++)d+=c->imu_to_body[3*i+k]*c->imu_to_body[3*j+k];
  if(!isfinite(d)||fabsf(d-(i==j?1.0f:0.0f))>0.01f)return false;
 }
 const float *r=c->imu_to_body;
 float det=r[0]*(r[4]*r[8]-r[5]*r[7])-r[1]*(r[3]*r[8]-r[5]*r[6])+r[2]*(r[3]*r[7]-r[4]*r[6]);
 if(fabsf(det-1)>0.01f)return false;
 for(unsigned i=0;i<2;i++)for(unsigned j=0;j<2;j++){
  float d=c->flow_to_body[2*i]*c->flow_to_body[2*j]+c->flow_to_body[2*i+1]*c->flow_to_body[2*j+1];
  if(!isfinite(d)||fabsf(d-(i==j?1.0f:0.0f))>0.01f)return false;
 }
 return isfinite(c->flow_rx_m)&&isfinite(c->flow_ry_m)&&
  isfinite(c->max_speed_mps)&&c->max_speed_mps>0 &&
  isfinite(c->min_height_m)&&isfinite(c->max_height_m)&&c->min_height_m>=0.08f&&c->max_height_m>c->min_height_m&&
  c->imu_age_ms>0&&c->imu_age_ms<=1000&&c->motion_age_ms>0&&c->motion_age_ms<=1000&&
  c->sync_ms<=c->motion_age_ms&&c->flow_delay_ms<=1000&&
  c->slip_on_frames>0&&c->slip_off_frames>0&&
  isfinite(c->flow_weight)&&c->flow_weight>=0&&c->flow_weight<=1&&
  isfinite(c->yaw_correction)&&c->yaw_correction>=0&&c->yaw_correction<=1&&
  isfinite(c->slip_threshold_mps)&&c->slip_threshold_mps>0&&
  isfinite(c->slip_yaw_rad_s)&&c->slip_yaw_rad_s>0&&
  isfinite(c->max_tilt_rad)&&c->max_tilt_rad>0&&c->max_tilt_rad<0.5f&&
  isfinite(c->max_tilt_rate)&&c->max_tilt_rate>0&&
  isfinite(c->max_yaw_rate)&&c->max_yaw_rate>0&&
  isfinite(c->gyro_bias[0])&&isfinite(c->gyro_bias[1])&&isfinite(c->gyro_bias[2]);
}
bool Nav_WheelKinematics(const NavConfig *c,const float v[4],float *x,float *y,float *w){
 if(!Nav_ConfigValid(c))return false;
 *x=(v[0]+v[1]+v[2]+v[3])*0.25f;
 *y=(-v[0]+v[1]+v[2]-v[3])*0.25f*c->lateral_sign;
 *w=(-v[0]+v[1]-v[2]+v[3])/(4*(c->half_length_m+c->half_width_m));return true;
}
void Nav_Init(NavState *s,const NavConfig *c){memset(s,0,sizeof *s);s->cfg=*c;s->out.flags=NAV_CAL_REQUIRED|NAV_SLIP_UNKNOWN;}
void Nav_PushImu(NavState *s,const NavImu *m){
 float w=m->q[0],x=m->q[1],y=m->q[2],z=m->q[3];
 float a[9]={1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y),
  2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x),2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)};
 float b[9]={0};const float *r=s->cfg.imu_to_body;
 for(unsigned i=0;i<3;i++)for(unsigned j=0;j<3;j++)for(unsigned k=0;k<3;k++)b[3*i+j]+=a[3*i+k]*r[3*j+k];
 NavAttitude t={.ms=m->sample_ms,.valid=true};
 t.yaw=atan2f(b[3],b[0]);t.roll=atan2f(b[7],b[8]);t.pitch=asinf(fmaxf(-1,fminf(1,-b[6])));
 for(unsigned i=0;i<3;i++)for(unsigned j=0;j<3;j++)t.gyro[i]+=r[3*i+j]*(m->gyro_rad_s[j]-s->cfg.gyro_bias[j]);
 if(s->attitude.valid){
  uint32_t elapsed=t.ms-s->attitude.ms;
  if(!elapsed)return;
  float allowed=0.10f+fabsf(t.gyro[2])*(float)elapsed*0.001f;
  if(elapsed<=s->cfg.imu_age_ms && fabsf(wrap(t.yaw-s->attitude.yaw))>allowed){
   s->out.imu_rejected++;s->out.flags|=NAV_IMU_JUMP;return;
  }
 }
 s->attitude=t;s->attitudes[s->ai]=t;s->ai=(uint8_t)((s->ai+1)%NAV_HISTORY);s->out.imu_rx_ms=m->sample_ms;
}
void Nav_InvalidateWheels(NavState *s){
 memset(s->wheels,0,sizeof s->wheels);memset(s->motions,0,sizeof s->motions);s->motion.valid=false;
}
void Nav_PushWheel(NavState *s,unsigned id,int64_t count,uint32_t now){
 if(id>=4)return;
 NavWheel *w=&s->wheels[id];uint32_t dt=now-w->rx_ms;
 bool ok=w->baseline && dt>=5 && dt<=250 && Nav_ConfigValid(&s->cfg);
 if(w->baseline && dt<5)return;
 if(ok){
  float scale=2*PI_F*s->cfg.radius_m/(s->cfg.counts_per_rev*s->cfg.gear_ratio);
  float v=(float)(count-w->counts)*scale*(float)s->cfg.wheel_sign[id]*1000.0f/(float)dt;
  if(!isfinite(v)||fabsf(v)>s->cfg.max_speed_mps){s->out.encoder_jumps++;s->out.flags|=NAV_ENCODER_JUMP;ok=false;}
  else {w->speed=v;w->mid_ms=w->rx_ms+dt/2;}
 }
 w->counts=count;w->rx_ms=now;w->baseline=true;w->valid=ok;w->updated=true;
 if(!ok){s->motion.valid=false;memset(s->motions,0,sizeof s->motions);return;}
 NavWheelMotion m={.valid=true};uint32_t max_age=0,min_age=UINT32_MAX,sum_age=0;
 for(unsigned i=0;i<4;i++){
  NavWheel *v=&s->wheels[i];if(!v->valid||!v->updated)return;
  uint32_t age=now-v->mid_ms;if(age>s->cfg.motion_age_ms)return;
  if(age>max_age)max_age=age;
  if(age<min_age)min_age=age;
  sum_age+=age;m.wheel[i]=v->speed;
 }
 if(max_age-min_age>s->cfg.sync_ms)return;
 m.ms=now-sum_age/4;
 if(!Nav_WheelKinematics(&s->cfg,m.wheel,&m.vx,&m.vy,&m.wz))return;
 for(unsigned i=0;i<4;i++)s->wheels[i].updated=false;
 s->motion=m;s->motions[s->wi]=m;s->wi=(uint8_t)((s->wi+1)%NAV_HISTORY);s->out.wheel_rx_ms=now;
}
void Nav_PushFlow(NavState *s,const NavFlow *f){
 if(!s->cfg.flow_enabled)return;
 s->flow=*f;s->have_flow=true;s->out.flow_rx_ms=f->sample_ms;
 /* Every frame's status supersedes the previous valid measurement. */
 s->flow_valid=false;
}
static const NavAttitude *att_at(const NavState *s,uint32_t t){
 const NavAttitude *a=NULL;uint32_t best=s->cfg.imu_age_ms+1;
 for(unsigned i=0;i<NAV_HISTORY;i++)if(s->attitudes[i].valid){uint32_t d=separation(s->attitudes[i].ms,t);if(d<best){best=d;a=&s->attitudes[i];}}
 return a;
}
static const NavWheelMotion *wheel_at(const NavState *s,uint32_t t){
 const NavWheelMotion *w=NULL;uint32_t best=s->cfg.sync_ms+1;
 for(unsigned i=0;i<NAV_HISTORY;i++)if(s->motions[i].valid){uint32_t d=separation(s->motions[i].ms,t);if(d<best){best=d;w=&s->motions[i];}}
 return w;
}
static void process_flow(NavState *s){
 const NavFlow *f=&s->flow;uint32_t t=f->sample_ms-s->cfg.flow_delay_ms;
 const NavAttitude *a=att_at(s,t);float h=(float)f->distance_mm*0.001f;
 if(f->restarted||!a||f->tof_status!=1||f->flow_status!=1||f->quality<s->cfg.min_quality||
    h<s->cfg.min_height_m||h>s->cfg.max_height_m||fabsf(a->roll)>s->cfg.max_tilt_rad||
    fabsf(a->pitch)>s->cfg.max_tilt_rad||fabsf(a->gyro[0])>s->cfg.max_tilt_rate||
    fabsf(a->gyro[1])>s->cfg.max_tilt_rate||fabsf(a->gyro[2])>s->cfg.max_yaw_rate){s->out.flow_rejected++;return;}
 float vx=(float)f->flow_x*h*0.01f,vy=(float)f->flow_y*h*0.01f;
 float x=s->cfg.flow_to_body[0]*vx+s->cfg.flow_to_body[1]*vy+a->gyro[2]*s->cfg.flow_ry_m;
 float y=s->cfg.flow_to_body[2]*vx+s->cfg.flow_to_body[3]*vy-a->gyro[2]*s->cfg.flow_rx_m;
 if(hypotf(x,y)>s->cfg.max_speed_mps){s->out.flow_rejected++;return;}
 s->flow_vx=x;s->flow_vy=y;s->flow_valid=true;s->flow_valid_ms=t;
 const NavWheelMotion *w=wheel_at(s,t);
 if(!w)return;
 if((s->slip_on||s->slip_off)&&!fresh(f->sample_ms,s->last_comparison_ms,s->cfg.motion_age_ms)){
  s->slip_on=s->slip_off=0;s->slip=false;
 }
 float residual=hypotf(x-w->vx,y-w->vy);s->out.slip_residual=residual;
 float k=s->cfg.half_length_m+s->cfg.half_width_m,ly=y*s->cfg.lateral_sign,rz=k*a->gyro[2];
 float expected[4]={x-ly-rz,x+ly+rz,x+ly-rz,x-ly+rz};
 float largest=0;
 for(unsigned i=0;i<4;i++){
  s->out.wheel_residual[i]=w->wheel[i]-expected[i];
  largest=fmaxf(largest,fabsf(s->out.wheel_residual[i]));
 }
 bool bad=residual>s->cfg.slip_threshold_mps || largest>s->cfg.slip_threshold_mps ||
          fabsf(w->wz-a->gyro[2])>s->cfg.slip_yaw_rad_s;
 if(bad){s->slip_off=0;if(s->slip_on<255)s->slip_on++;if(s->slip_on>=s->cfg.slip_on_frames)s->slip=true;}
 else {s->slip_on=0;if(s->slip_off<255)s->slip_off++;if(s->slip_off>=s->cfg.slip_off_frames)s->slip=false;}
 s->last_comparison_ms=f->sample_ms;
}
void Nav_Step(NavState *s,uint32_t now){
 uint32_t sticky=s->out.flags&(NAV_ENCODER_JUMP|NAV_IMU_JUMP);
 s->out.flags=sticky|NAV_SLIP_UNKNOWN;s->out.sample_ms=now;
 uint32_t elapsed=now-s->last_step_ms;s->last_step_ms=now;
 bool started=s->clock_started;s->clock_started=true;
 if(!Nav_ConfigValid(&s->cfg)){s->out.flags|=NAV_CAL_REQUIRED;s->out.vx_mps=s->out.vy_mps=s->out.wz_rad_s=0;return;}
 bool imu=s->attitude.valid&&fresh(now,s->attitude.ms,s->cfg.imu_age_ms);
 bool wheel=s->motion.valid&&fresh(now,s->motion.ms,s->cfg.motion_age_ms);
 if(!s->cfg.flow_enabled){
  s->have_flow=s->flow_valid=s->slip=false;s->slip_on=s->slip_off=0;
  s->flow_vx=s->flow_vy=0;
 }
 if(s->have_flow){process_flow(s);s->have_flow=false;}
 bool flow=s->cfg.flow_enabled&&s->flow_valid&&fresh(now,s->flow_valid_ms,s->cfg.motion_age_ms);
 if(imu)s->out.flags|=NAV_IMU_VALID;
 if(wheel)s->out.flags|=NAV_WHEEL_VALID;
 if(flow)s->out.flags|=NAV_FLOW_VALID;
 bool comparable=flow&&wheel&&imu&&(s->slip_on||s->slip_off)&&fresh(now,s->last_comparison_ms,s->cfg.motion_age_ms);
 if(comparable){s->out.flags&=~NAV_SLIP_UNKNOWN;if(s->slip)s->out.flags|=NAV_SLIP;}
 s->out.wheel_vx=s->motion.vx;s->out.wheel_vy=s->motion.vy;
 s->out.flow_vx=s->flow_vx;s->out.flow_vy=s->flow_vy;
 float x=0,y=0;
 if(wheel){x=s->motion.vx;y=s->motion.vy;}
 if(flow){float weight=(!wheel||(comparable&&s->slip))?1.0f:s->cfg.flow_weight;
  x=(1-weight)*x+weight*s->flow_vx;y=(1-weight)*y+weight*s->flow_vy;}
 bool planar=imu&&fabsf(s->attitude.roll)<=s->cfg.max_tilt_rad&&fabsf(s->attitude.pitch)<=s->cfg.max_tilt_rad;
 if(imu&&!planar)s->out.flags|=NAV_NONPLANAR;
 bool usable=planar&&(wheel||flow);
 if(!usable||(started&&elapsed>50)){
  if(s->pose_started)s->continuity_lost=true;
  s->out.vx_mps=s->out.vy_mps=s->out.wz_rad_s=0;
  s->out.flags|=NAV_DEGRADED;
 } else {
  float dt=started?(float)elapsed*0.001f:0;
  if(!s->pose_started){s->pose_started=true;s->yaw_offset=s->attitude.yaw;s->out.yaw_rad=0;dt=0;}
  float previous=s->out.yaw_rad;
  s->out.yaw_rad=wrap(previous+s->attitude.gyro[2]*dt);
  if(s->last_yaw_ms!=s->attitude.ms){
   float error=wrap(s->attitude.yaw-s->yaw_offset-s->out.yaw_rad);
   if(fabsf(error)<0.25f)s->out.yaw_rad=wrap(s->out.yaw_rad+s->cfg.yaw_correction*error);
   s->last_yaw_ms=s->attitude.ms;
  }
  float mid=previous+0.5f*wrap(s->out.yaw_rad-previous),cs=cosf(mid),sn=sinf(mid);
  s->out.x_m+=(cs*x-sn*y)*dt;s->out.y_m+=(sn*x+cs*y)*dt;
  s->out.vx_mps=x;s->out.vy_mps=y;s->out.wz_rad_s=s->attitude.gyro[2];
  if(!s->cfg.flow_enabled&&wheel)s->out.flags|=NAV_WHEEL_IMU;
  else s->out.flags|=(wheel&&flow)?NAV_FUSED:NAV_DEGRADED;
  if(!s->continuity_lost)s->out.flags|=NAV_POSE_VALID;
 }
 if(s->continuity_lost)s->out.flags|=NAV_CONTINUITY_LOST;
}

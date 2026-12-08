#include "robot.h"
#include <math.h>
float clampf(float x,float lo,float hi){return x<lo?lo:(x>hi?hi:x);}
int32_t encoder_delta16(uint16_t c,uint16_t p) {
    uint32_t d=((uint32_t)c-(uint32_t)p)&0xffffu;
    return d>=32768u?(int32_t)d-65536:(int32_t)d;
}
float speed_pi(PI *pi,const Params *p,float t,float m,float dt) {
    if(fabsf(t)<0.002f){pi->integral=0;return 0;}
    const float err=t-m;
    const float ff=p->speed_ff*t+copysignf(p->duty_deadzone,t);
    const float candidate=clampf(pi->integral+p->speed_ki*err*dt,-p->duty_limit,p->duty_limit);
    const float raw=ff+p->speed_kp*err+candidate;
    if(fabsf(raw)<=p->duty_limit||(raw>p->duty_limit&&err<0)||(raw< -p->duty_limit&&err>0))
        pi->integral=candidate;
    /* PI is not allowed to reverse a wheel against its target at low speed.
       This avoids negative braking chatter; zero target selects coast. */
    float out=clampf(ff+p->speed_kp*err+pi->integral,-p->duty_limit,p->duty_limit);
    if(out*t<0)out=0;
    return out;
}
void mecanum_inverse(float x,float y,float w,float k,float limit,float o[4]) {
    o[FL]=x-y-k*w;o[FR]=x+y+k*w;o[RL]=x+y-k*w;o[RR]=x-y+k*w;
    float peak=limit;
    for(unsigned i=0;i<4;i++)if(fabsf(o[i])>peak)peak=fabsf(o[i]);
    for(unsigned i=0;i<4;i++)o[i]*=limit/peak;
}
void mecanum_forward(const float v[4],float k,float *x,float *y,float *w) {
    *x=(v[0]+v[1]+v[2]+v[3])*0.25f;
    *y=(-v[0]+v[1]+v[2]-v[3])*0.25f;
    *w=(-v[0]+v[1]-v[2]+v[3])/(4*k);
}
bool line_position(uint8_t mask,float pitch,float *pos,unsigned *count) {
    float sum=0;unsigned n=0;
    for(unsigned i=0;i<8;i++)if(mask&(1u<<i)){sum+=(3.5f-(float)i)*pitch;n++;}
    *count=n;
    if(n==0)return false;
    *pos=sum/(float)n;return true;
}

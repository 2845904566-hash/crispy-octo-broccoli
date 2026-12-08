#include "d24a.h"
#include <math.h>
#include <string.h>

bool d24a_plan(const RobotOutput *out,const Params *p,int8_t last[WHEELS],D24APlan *plan) {
    memset(plan,0,sizeof(*plan));
    bool valid=true,active=false;
    int8_t signs[WHEELS];
    float duty[WHEELS];
    for(unsigned i=0;i<WHEELS;i++) {
        if(!isfinite(out->duty[i])||(p->motor_sign[i]!=1&&p->motor_sign[i]!=-1))valid=false;
        duty[i]=out->duty[i]*(float)p->motor_sign[i];
        if(duty[i]>D24A_DUTY_LIMIT)duty[i]=D24A_DUTY_LIMIT;
        if(duty[i]<-D24A_DUTY_LIMIT)duty[i]=-D24A_DUTY_LIMIT;
        signs[i]=duty[i]>0.001f?1:(duty[i]<-0.001f?-1:0);
        active|=signs[i]!=0;
    }
    if(!valid||!out->enabled||!active) {
        memset(last,0,WHEELS*sizeof(*last));return valid;
    }
    plan->stby=true;
    for(unsigned i=0;i<WHEELS;i++) {
        if(!signs[i]||(last[i]&&signs[i]!=last[i])) {
            /* TB6612 Stop/high-Z: IN1=IN2=0, PWM=1, STBY=1.
             * PWM=0 would short-brake instead. Reversal waits one 10 ms tick. */
            plan->pwm[i]=D24A_PWM_COUNTS;
        } else {
            plan->in1[i]=signs[i]>0;
            plan->in2[i]=signs[i]<0;
            plan->pwm[i]=(uint16_t)(fabsf(duty[i])*(float)D24A_PWM_COUNTS);
        }
        last[i]=signs[i];
    }
    return true;
}

#include "d24a.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static void off(const D24APlan *q,const int8_t last[WHEELS]) {
    assert(!q->stby);
    for(unsigned i=0;i<WHEELS;i++){assert(!q->pwm[i]&&!q->in1[i]&&!q->in2[i]);assert(!last[i]);}
}
int main(void) {
    Params p;params_defaults(&p);
    for(unsigned i=0;i<WHEELS;i++)p.motor_sign[i]=1;
    RobotOutput out={0};D24APlan q;int8_t last[WHEELS]={0};
    assert(d24a_plan(&out,&p,last,&q));off(&q,last);
    out.enabled=true;assert(d24a_plan(&out,&p,last,&q));off(&q,last);
    for(unsigned wheel=0;wheel<WHEELS;wheel++) {
        out=(RobotOutput){.enabled=true};out.duty[wheel]=0.25f;
        assert(d24a_plan(&out,&p,last,&q));assert(q.stby);
        for(unsigned i=0;i<WHEELS;i++) {
            if(i==wheel){assert(q.in1[i]&&!q.in2[i]);assert(q.pwm[i]==800);}
            else{assert(!q.in1[i]&&!q.in2[i]);assert(q.pwm[i]==3200);}
        }
        out.duty[wheel]=-0.25f;
        assert(d24a_plan(&out,&p,last,&q));assert(!q.in1[wheel]&&!q.in2[wheel]&&q.pwm[wheel]==3200);
        assert(d24a_plan(&out,&p,last,&q));assert(!q.in1[wheel]&&q.in2[wheel]&&q.pwm[wheel]==800);
        out.enabled=false;assert(d24a_plan(&out,&p,last,&q));off(&q,last);
    }
    /* All motor signs, mixed directions, saturation and non-finite rejection. */
    for(unsigned mask=0;mask<16;mask++) {
        out=(RobotOutput){0};assert(d24a_plan(&out,&p,last,&q));
        out.enabled=true;
        for(unsigned i=0;i<WHEELS;i++){p.motor_sign[i]=(mask&(1u<<i))?-1:1;out.duty[i]=2.0f;}
        assert(d24a_plan(&out,&p,last,&q));assert(q.stby);
        for(unsigned i=0;i<WHEELS;i++){
            assert(q.pwm[i]<=2240&&q.pwm[i]>=2239);
            assert(q.in1[i]==(p.motor_sign[i]>0));assert(q.in2[i]==(p.motor_sign[i]<0));
        }
    }
    for(unsigned i=0;i<WHEELS;i++){
        float saved=out.duty[i];out.duty[i]=NAN;assert(!d24a_plan(&out,&p,last,&q));off(&q,last);
        out.duty[i]=INFINITY;assert(!d24a_plan(&out,&p,last,&q));off(&q,last);out.duty[i]=saved;
        int8_t sign=p.motor_sign[i];p.motor_sign[i]=0;assert(!d24a_plan(&out,&p,last,&q));off(&q,last);p.motor_sign[i]=sign;
    }
    out=(RobotOutput){.enabled=true,.duty={0.0009f,-0.0009f,0,0}};
    assert(d24a_plan(&out,&p,last,&q));off(&q,last);
    puts("D24A PASS: common enable, four wheel routing, individual coast, reversal, signs, saturation, invalid command shutdown");
    return 0;
}

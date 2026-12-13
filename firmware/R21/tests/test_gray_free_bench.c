#include "robot.h"
#include <assert.h>
#include <stdio.h>

/* No fresh gray frames at all. Numeric CPR here is synthetic test data only. */
int main(void) {
    Robot r; Params p; RobotInput in={0}; RobotOutput out;
    params_defaults(&p); robot_init(&r,&p,1000);
    assert(!robot_drive(&r,.05f,0,0,500,1000));
    assert(robot_test(&r,FL,.15f,500,1000));
    for(unsigned ms=1010;ms<1500;ms+=10) {
        in.now_ms=ms;robot_step(&r,&in,&out);
        assert(r.state==TEST_WHEEL && r.fault==F_NONE && out.enabled);
        assert(out.duty[FL]==.15f && out.duty[FR]==0 && out.duty[RL]==0 && out.duty[RR]==0);
    }
    in.now_ms=1500;robot_step(&r,&in,&out);
    assert(r.state==IDLE && !out.enabled);
    for(unsigned i=0;i<4;i++)p.cpr[i]=2000;
    p.calibrated=true;robot_init(&r,&p,2000);
    assert(robot_drive(&r,.05f,0,0,500,2000));
    for(unsigned ms=2010;ms<2500;ms+=10) {
        in.now_ms=ms;robot_step(&r,&in,&out);
        assert(r.state==MANUAL && r.fault==F_NONE && out.enabled);
    }
    in.now_ms=2500;robot_step(&r,&in,&out);
    assert(r.state==IDLE && !out.enabled);
    assert(robot_test(&r,RR,.15f,500,2500));
    in.estop=true;in.now_ms=2510;robot_step(&r,&in,&out);
    assert(r.state==FAULT && r.fault==F_ESTOP && !out.enabled);
    puts("PASS gray-free bench: uncalibrated single wheel, calibrated manual drive, deadlines, estop");
    return 0;
}

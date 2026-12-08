#include "robot.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    Robot r;
    RobotInput in;
    RobotOutput out;
    float remainder[4];
} Bench;
static void init(Bench *b) {
    Params p;
    memset(b,0,sizeof(*b));
    params_defaults(&p);
    p.calibrated=true;
    for(unsigned i=0;i<4;i++) p.cpr[i]=1000;
    robot_init(&b->r,&p,0);
    b->r.cargo_enabled=true;
    b->r.cargo_ready=true;
    b->in.black_mask=0x18;
    b->in.gray_frame=1;
    assert(robot_start(&b->r,&b->in));
}
static void tick(Bench *b) {
    b->in.now_ms+=10;
    b->in.gray_ms=b->in.now_ms;
    b->in.gray_frame++;
    for(unsigned i=0;i<4;i++){
        float speed=b->out.enabled ? b->r.target[i] : 0;
        float counts=speed*0.01f*b->r.p.cpr[i]/(3.141593f*b->r.p.wheel_diameter_m)
                     *b->r.p.encoder_sign[i]+b->remainder[i];
        b->in.encoder_delta[i]=(int32_t)roundf(counts);
        b->remainder[i]=counts-b->in.encoder_delta[i];
    }
    robot_step(&b->r,&b->in,&b->out);
}
static void mission(unsigned ir_mask) {
    Bench b;
    init(&b);
    b.in.ir_mask=(uint8_t)ir_mask;
    for(unsigned i=0;i<STATIONS;i++) b.r.p.station_offset_m[i]=0.025f+(float)i*0.012f;
    b.r.p.left_trim_m=-0.012f;
    b.r.p.right_trim_m=0.011f;
    for(unsigned station=1;station<=5;station++) {
        for(unsigned i=0;i<180;i++) tick(&b);
        b.in.black_mask=0xff;
        for(unsigned i=0;i<5;i++) tick(&b);
        b.in.black_mask=0x18;
        for(unsigned i=0;i<400 && b.r.state!=CARGO_ACTIVE;i++) tick(&b);
        assert(b.r.marker_count==station && b.r.state==CARGO_ACTIVE);
        unsigned side=station==2 || station==4 || station==5 ? LEFT_GATE : RIGHT_GATE;
        unsigned pushed=0,retracted=0,opened=0,unloaded=0,rotated=0;
        for(unsigned i=0;i<6000 && b.r.state==CARGO_ACTIVE;i++) {
            Cargo *c=&b.r.cargo;
            if(c->phase==C_OPEN) assert(fabsf(c->forward-c->pickup_travel-(side==LEFT_GATE?b.r.p.left_trim_m:b.r.p.right_trim_m))<0.006f);
            if(c->phase==C_TURN) rotated=1;
            if(c->phase==C_DROP_FORWARD) assert(b.r.yaw_rad<-1.50f && b.r.yaw_rad>-1.65f);
            if(c->phase==C_DROP_OPEN) assert(c->forward>DROP_FORWARD_M-0.005f);
            if(c->phase==C_DROP_CLOSE) assert(c->left>DROP_CLEAR_LEFT_M-0.005f);
            if(c->phase==C_TRIM) assert(fabsf(c->pickup_travel-b.r.p.station_offset_m[station-1])<0.008f);
            assert(!robot_resume(&b.r,b.in.now_ms));
            tick(&b);
            assert(!(b.out.tt_left && b.out.tt_right));
            int cmd=side==LEFT_GATE ? b.out.tt_left : b.out.tt_right;
            if(cmd) {
                int polarity=side==LEFT_GATE ? LEFT_PUSH_POLARITY : RIGHT_PUSH_POLARITY;
                assert(!b.out.enabled);
                if(cmd==polarity) {
                    assert(b.out.open_gates==side);
                    pushed++;
                } else {
                    assert(cmd==-polarity && b.out.open_gates==0);
                    retracted++;
                }
            }
            if(b.out.open_gates==side) opened++;
            if(b.out.open_gates==BOTH_GATES) unloaded++;
        }
        assert(opened && pushed==b.r.p.tt_push_ms[side==LEFT_GATE?0:1]/10u && retracted==b.r.p.tt_extend_ms[side==LEFT_GATE?0:1]/10u);
        assert(b.r.cargo_ready);
        assert((rotated!=0)==(station==5));
        assert((unloaded!=0)==(station==5));
        assert(b.r.state==(station==5?DONE:FOLLOW));
        assert(b.r.marker_count==station);
        b.in.ir_mask=(uint8_t)ir_mask;
        b.in.black_mask=0x18;
    }
}
static void parking_timeout(void) {
    Bench b;
    init(&b);
    b.r.marker_count=1;
    cargo_begin(&b.r,&b.in);
    /* No encoder movement for longer than the seek deadline. */
    b.in.now_ms=CARGO_MOTION_LIMIT_MS+10u;
    b.r.last_step_ms=b.in.now_ms-10u;
    b.in.gray_ms=b.in.now_ms;
    robot_step(&b.r,&b.in,&b.out);
    assert(b.r.fault==F_CARGO_TIMEOUT && !b.out.tt_left && !b.out.tt_right);
}
static void deployment(void) {
    Bench b;
    init(&b);
    robot_stop(&b.r);
    assert(cargo_prepare(&b.r,0,true));
    unsigned active=0;
    b.in.black_mask=0;
    for(unsigned i=0;i<(ROBOT_POWER_ON_WAIT_MS+TT_INITIAL_MS)/10u;i++) {
        assert(!robot_start(&b.r,&b.in));
        assert(!robot_drive(&b.r,0.03f,0,0,100,b.in.now_ms));
        assert(!robot_test(&b.r,0,0.1f,100,b.in.now_ms));
        tick(&b);
        assert(!b.out.enabled);
        if(b.out.tt_left || b.out.tt_right) {
            assert(b.out.tt_left==-1 && b.out.tt_right==1);
            active++;
        }
    }
    assert(active==TT_INITIAL_MS/10u && b.r.cargo_ready && b.r.state==IDLE);
    assert(b.r.power_on_waiting);
    b.in.black_mask=0x18;
    for(unsigned i=0;i<8;i++) {
        tick(&b);
        robot_power_on_tick(&b.r,&b.in);
    }
    assert(b.r.state==FOLLOW);
    robot_stop(&b.r);
    assert(cargo_prepare(&b.r,b.in.now_ms,false));
    for(unsigned i=0;i<320;i++) tick(&b);
    assert(b.out.tt_left && b.out.tt_right);
    b.in.estop=true;
    tick(&b);
    assert(b.r.state==FAULT && !b.r.cargo_ready);
    assert(!b.out.tt_left && !b.out.tt_right);
    robot_stop(&b.r);
    b.in.estop=false;
    assert(!robot_start(&b.r,&b.in));
}

static void delayed_follow(void) {
    Bench b;init(&b);
    for(unsigned i=0;i<100;i++) tick(&b);
    b.in.black_mask=0xff;
    for(unsigned i=0;i<3;i++) tick(&b);
    assert(b.r.station_pending && b.r.marker_count==1);
    uint32_t detected=b.in.now_ms, deadline=b.r.station_deadline_ms;
    assert(deadline-detected==1000u);
    /* A second bar during the delay cannot count as another station. */
    b.in.black_mask=0x18;
    for(unsigned i=0;i<40;i++) tick(&b);
    b.in.black_mask=0xff;
    for(unsigned i=0;i<5;i++) tick(&b);
    b.in.black_mask=0x30; /* curve/side error must still cause active tracking */
    for(unsigned i=0;i<54;i++) {
        tick(&b);
        assert(b.r.station_pending && b.r.marker_count==1);
        assert(b.r.state==FOLLOW && b.r.body_vx>0 && b.r.body_vy!=0);
        assert(!b.out.tt_left && !b.out.tt_right && !b.out.open_gates);
    }
    assert(b.in.now_ms==detected+990u);
    tick(&b);
    assert(b.in.now_ms==deadline && !b.r.station_pending && b.r.state==APPROACH);
    assert(b.r.body_vx==0 && !b.out.tt_left && !b.out.tt_right);
    for(unsigned i=0;i<100 && b.r.state!=CARGO_ACTIVE;i++) tick(&b);
    assert(b.r.state==CARGO_ACTIVE && b.r.marker_count==1);
    /* Per-station override and uint32_t wraparound. */
    init(&b);b.r.p.station_follow_ms[1]=70u;b.r.marker_count=1;
    b.in.now_ms=UINT32_MAX-50u;b.in.gray_ms=b.in.now_ms;
    b.r.last_step_ms=b.in.now_ms;b.r.started_ms=b.in.now_ms;
    b.in.black_mask=0xff;
    for(unsigned i=0;i<3;i++) tick(&b);
    assert(b.r.marker_count==2 && b.r.station_pending);
    b.in.black_mask=0x18;
    for(unsigned i=0;i<6;i++) {tick(&b);assert(b.r.station_pending);}
    tick(&b);assert(!b.r.station_pending && b.r.state!=FOLLOW);
    init(&b);b.r.p.station_follow_ms[0]=0;
    b.in.black_mask=0xff;
    for(unsigned i=0;i<3;i++) tick(&b);
    assert(!b.r.station_pending && b.r.state==CARGO_ACTIVE);
    /* Loss, stale samples and ESTOP still stop during the timed follow. */
    for(unsigned failure=0;failure<3;failure++) {
        init(&b);b.in.black_mask=0xff;
        for(unsigned i=0;i<3;i++) tick(&b);
        assert(b.r.station_pending);
        if(failure==0) {
            b.in.black_mask=0;
            for(unsigned i=0;i<60 && b.r.state!=FAULT;i++) tick(&b);
            assert(b.r.fault==F_LINE_LOST);
        } else {
            b.in.now_ms+=10;b.in.estop=failure==2;
            if(failure==1)b.in.gray_ms=b.in.now_ms-31;
            robot_step(&b.r,&b.in,&b.out);
            assert(b.r.fault==(failure==1?F_SENSOR_STALE:F_ESTOP));
        }
        assert(b.r.state==FAULT && !b.r.station_pending && !b.out.enabled);
        assert(!b.out.tt_left && !b.out.tt_right);
    }
    init(&b);b.in.black_mask=0xff;
    for(unsigned i=0;i<3;i++) tick(&b);
    /* A new loss just as the deadline expires must not start a blind pickup. */
    b.r.station_deadline_ms=b.in.now_ms+10;b.in.black_mask=0;tick(&b);
    assert(b.r.fault==F_LINE_LOST && !b.out.tt_left && !b.out.tt_right);
    puts("DELAY PASS: 1s active curved-line following, duplicate marker lock, braking before cargo, zero/per-station delays, clock wrap, loss/stale/ESTOP protections");
}
static void unequal_strokes(void) {
    Bench b;init(&b);robot_stop(&b.r);
    b.r.p.tt_initial_ms[0]=1300;b.r.p.tt_initial_ms[1]=1450;
    assert(cargo_prepare(&b.r,0,false));
    unsigned left=0,right=0;
    for(unsigned i=0;i<450;i++) {
        tick(&b);
        left+=b.out.tt_left!=0;right+=b.out.tt_right!=0;
    }
    assert(left==130 && right==145 && b.r.cargo_ready);
    for(unsigned side=LEFT_GATE;side<=RIGHT_GATE;side++) {
        init(&b);b.r.marker_count=side==LEFT_GATE?2:1;
        b.r.p.station_offset_m[b.r.marker_count-1]=0;
        unsigned index=side==LEFT_GATE?0:1;
        b.r.p.tt_push_ms[index]=1610;b.r.p.tt_extend_ms[index]=1670;
        cargo_begin(&b.r,&b.in);
        unsigned pushed=0,outward=0;
        for(unsigned i=0;i<1000 && b.r.state==CARGO_ACTIVE;i++) {
            tick(&b);
            int cmd=side==LEFT_GATE?b.out.tt_left:b.out.tt_right;
            int polarity=side==LEFT_GATE?LEFT_PUSH_POLARITY:RIGHT_PUSH_POLARITY;
            pushed+=cmd==polarity;outward+=cmd==-polarity;
        }
        assert(pushed==161 && outward==167 && b.r.state==FOLLOW && b.r.cargo_ready);
    }
    puts("STROKE PASS: independent left/right startup and push/extend timing, verified physical polarities");
}

int main(void) {
    delayed_follow();
    unequal_strokes();
    assert(servo_limited_pulse(1500,120)==servo_limited_pulse(1500,90));
    assert(servo_limited_pulse(1500,-120)==servo_limited_pulse(1500,-90));
    assert(LEFT_OPEN_US==2344 && RIGHT_OPEN_US==656);
    deployment();
    mission(0);mission(LEFT_GATE);mission(BOTH_GATES);
    parking_timeout();
    Bench b;init(&b);
    robot_stop(&b.r);
    assert(cargo_jog(&b.r,RIGHT_GATE,1,100,0));
    for(int i=0;i<47;i++) tick(&b);
    assert(b.out.tt_right==RIGHT_PUSH_POLARITY);
    assert(!b.r.cargo_ready);
    b.in.estop=true;tick(&b);
    assert(b.r.fault==F_ESTOP && !b.out.tt_right && !b.out.enabled);
    puts("CARGO PASS: deployment before drive, interrupted deployment locked, physical left OUT3/4 and right OUT1/2, configurable 1.3s initial and 1.6s inward/outward; five markers, no resume bypass, signed return, clockwise turn, forward drop and left clearance; per-station distances with IR disconnected, low or high; seek timeout; TT stop");
    return 0;
}

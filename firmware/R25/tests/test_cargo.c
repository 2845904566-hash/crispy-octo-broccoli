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
        unsigned pushed=0,retracted=0,opened=0,unloaded=0,rotated=0,extra_out=0,pre_out=0;
        unsigned pre_in=0,gap=0,turn_hold=0,right_in=0,drop_hold=0,open_ticks=0;
        float forward_peak=0,left_peak=0,exit_peak=0,exit_wheel_peak=0;
        unsigned lo=0,lc=0,ro=0,rc=0,left_only=0,right_only=0,left_close_only=0;
        unsigned exit_ticks=0,brake_ticks=0;
        for(unsigned i=0;i<6000 && b.r.state==CARGO_ACTIVE;i++) {
            Cargo *c=&b.r.cargo;
            if(c->phase==C_OPEN) assert(fabsf(c->forward-c->pickup_travel-(side==LEFT_GATE?b.r.p.left_trim_m:b.r.p.right_trim_m))<0.006f);
            if(c->phase==C_TURN) {
                assert(station==5 && pre_out==200 && turn_hold==20 && !b.out.tt_left && !b.out.tt_right);
                rotated=1;
            }
            if(c->phase==C_DROP_FORWARD) {
                assert(fabsf(b.r.yaw_rad-FIFTH_TURN_RAD*b.r.p.fifth_turn_scale)<0.075f);
                forward_peak=fmaxf(forward_peak,b.r.body_vx);
            }
            if(c->phase==C_DROP_LEFT) {
                assert(extra_out==300 && drop_hold==20 && !b.out.tt_left && !b.out.tt_right);
                assert(b.out.open_gates==BOTH_GATES && fabsf(b.r.p.clear_left_m-.200f)<.0001f);
                left_peak=fmaxf(left_peak,b.r.body_vy);
            }
            if(c->phase==C_DROP_OPEN || c->phase==C_DROP_RIGHT_IN) assert(fabsf(c->forward-b.r.p.drop_m)<0.008f);
            assert(c->phase!=C_DROP_CLOSE);
            if(c->phase==C_DROP_LEFT && b.r.cargo.left>=b.r.p.clear_left_m-.002f)
                assert(fabsf(c->left-b.r.p.clear_left_m)<0.008f);
            if(c->phase==C_TRIM) assert(fabsf(c->pickup_travel-b.r.p.station_offset_m[station-1])<0.008f);
            assert(!robot_resume(&b.r,b.in.now_ms));
            bool exiting=c->phase==C_EXIT_FORWARD;
            if(exiting) b.in.black_mask=0; /* final departure does not require a black line */
            tick(&b);
            unsigned l=b.out.left_us,rr=b.out.right_us;
            assert(!l || l==1440 || l==1560);
            assert(!rr || rr==1440 || rr==1560);
            lo+=l==1560;lc+=l==1440;ro+=rr==1440;rc+=rr==1560;
            if(c->phase==C_DROP_CLOSE) {
                uint32_t age=b.in.now_ms-c->since;
                assert(age<1100 && rr==(age<900?1560u:0u) && l==1440);
                left_close_only+=!rr;
            } else if(c->phase==C_DROP_OPEN) {
                uint32_t age=b.in.now_ms-c->since;
                assert(l==(age<LEFT_OPEN_MS?1560u:0u) && rr==(age<RIGHT_OPEN_MS?1440u:0u));
                right_only+=!l && rr;left_only+=l && !rr;
            } else if(c->phase==C_OPEN) {
                assert(l==(side==LEFT_GATE?1560u:0u) && rr==(side==RIGHT_GATE?1440u:0u));
            } else if(c->phase==C_EXTEND) {
                uint32_t age=b.in.now_ms-c->since;
                assert((b.out.tt_left!=0 || b.out.tt_right!=0)==(age<(station==5 ? 800u : 1000u)));
                assert(!b.out.enabled);
                assert(l==(side==LEFT_GATE && age>=400 && age<1500?1440u:0u));
                assert(rr==(side==RIGHT_GATE && age>=400 && age<1300?1560u:0u));
            } else assert(!l && !rr);
            if(exiting) {
                exit_ticks++;
                assert(b.r.fault==F_NONE && b.out.open_gates==BOTH_GATES);
                assert(!b.out.tt_left && !b.out.tt_right && b.r.body_vy==0);
                assert(b.r.body_vx<=b.r.p.exit_mps+0.0001f);
                exit_peak=fmaxf(exit_peak,b.r.body_vx);
                float mean=(b.r.target[0]+b.r.target[1]+b.r.target[2]+b.r.target[3])*0.25f;
                exit_wheel_peak=fmaxf(exit_wheel_peak,mean);
                if(b.r.body_vx>0 && b.r.body_vx<0.15f)brake_ticks++;
            }
            if(c->phase==C_DROP_RIGHT_IN) {
                assert(station==5 && pushed==200 && retracted==80 && !open_ticks);
                assert(!b.out.enabled && !b.out.open_gates && !l && !rr);
                assert(b.out.tt_right==RIGHT_PUSH_POLARITY && !b.out.tt_left);
                right_in++;
            } else if(c->phase==C_DROP_OPEN) {
                assert(right_in==80 && !b.out.tt_left && !b.out.tt_right && !b.out.enabled);
                open_ticks++;
            } else if(c->phase==C_DROP_OUT_SETTLE) {
                assert(extra_out==300 && b.out.open_gates==BOTH_GATES);
                assert(!b.out.enabled && !b.out.tt_left && !b.out.tt_right && !l && !rr);
                drop_hold++;
            } else if(station==5 && b.out.tt_right) {
                assert(open_ticks==115 && right_in==80);
                assert(b.out.tt_right==-RIGHT_PUSH_POLARITY && !b.out.tt_left);
                assert(!b.out.enabled && b.out.open_gates==BOTH_GATES);
                assert(c->phase==C_DROP_RIGHT_OUT && b.in.now_ms-c->since==extra_out*10u);
                assert(b.r.body_vy==0 && !l && !rr);
                extra_out++;
            }
            assert(!(b.out.tt_left && b.out.tt_right));
            int cmd=side==LEFT_GATE ? b.out.tt_left : b.out.tt_right;
            if(c->phase==C_FIFTH_LEFT_IN) {
                assert(station==5 && !rotated && !opened && !b.out.enabled && !b.out.open_gates);
                assert(b.out.tt_left==LEFT_PUSH_POLARITY && !b.out.tt_right && !l && !rr);
                pre_in++;
            } else if(c->phase==C_FIFTH_REVERSE_WAIT || c->phase==C_FIFTH_OUT_SETTLE) {
                assert(!b.out.enabled && !b.out.tt_left && !b.out.tt_right && !b.out.open_gates);
                assert(!l && !rr && pre_in==80 && !rotated);
                if(c->phase==C_FIFTH_REVERSE_WAIT) {assert(!pre_out);gap++;}
                else {assert(pre_out==200);turn_hold++;}
            } else if(c->phase==C_FIFTH_LEFT_OUT) {
                assert(pre_in==80 && gap==20);
                assert(station==5 && !rotated && !opened && !b.out.enabled);
                assert(!b.out.open_gates && !l && !rr && !b.out.tt_right);
                assert(b.out.tt_left==-LEFT_PUSH_POLARITY);
                pre_out++;
            } else if(cmd) {
                int polarity=side==LEFT_GATE ? LEFT_PUSH_POLARITY : RIGHT_PUSH_POLARITY;
                assert(!b.out.enabled);
                if(cmd==polarity) {
                    assert(b.out.open_gates==side);
                    pushed++;
                } else {
                    assert(cmd==-polarity);
                    assert(b.out.open_gates==(retracted<PICKUP_CLOSE_AFTER_OUT_MS/10u ? side : 0));
                    retracted++;
                }
            }
            if(b.out.open_gates==side) opened++;
            if(b.out.open_gates==BOTH_GATES) unloaded++;
        }
        unsigned nl=(side==LEFT_GATE)+(station==5), nr=(side==RIGHT_GATE)+(station==5);
        assert(lo*10==LEFT_OPEN_MS*nl && lc==110*(side==LEFT_GATE) && ro==100*nr && rc==90*(side==RIGHT_GATE));
        assert(right_only==0 && left_only==(station==5?15u:0u));
        assert(left_close_only==0);
        assert(pre_out==(station==5 ? 200u : 0u));
        assert(opened && pushed==(station==5 ? 200u : 100u) && retracted==(station==5 ? 80u : 100u));
        assert(extra_out==(station==5 ? 300u : 0u));
        assert(b.r.cargo_ready);
        assert((rotated!=0)==(station==5));
        assert((unloaded!=0)==(station==5));
        if(station==5) {
            assert(forward_peak>0.099f && forward_peak<=b.r.p.drop_mps+0.0001f);
            assert(left_peak>0.099f && left_peak<=b.r.p.drop_mps+0.0001f);
            assert(exit_ticks && brake_ticks && exit_peak>0.249f && exit_wheel_peak>0.225f);
            assert(fabsf(b.r.cargo.forward-b.r.p.exit_m)<0.008f);
            assert(b.out.open_gates==BOTH_GATES && !b.out.left_us && !b.out.right_us);
            tick(&b);assert(!b.out.enabled);
        }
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
    unsigned active_left=0,active_right=0;
    b.in.black_mask=0;
    for(unsigned i=0;i<(ROBOT_POWER_ON_WAIT_MS+TT_INITIAL_MS)/10u;i++) {
        assert(!robot_start(&b.r,&b.in));
        assert(!robot_drive(&b.r,0.03f,0,0,100,b.in.now_ms));
        assert(!robot_test(&b.r,0,0.1f,100,b.in.now_ms));
        tick(&b);
        assert(!b.out.enabled && !b.out.left_us && !b.out.right_us);
        if(b.out.tt_left) {assert(b.out.tt_left==-LEFT_PUSH_POLARITY);active_left++;}
        if(b.out.tt_right) {assert(b.out.tt_right==-RIGHT_PUSH_POLARITY);active_right++;}
    }
    assert(active_left==100 && active_right==100);
    assert(active_left==b.r.p.tt_initial_ms[0]/10u && active_right==b.r.p.tt_initial_ms[1]/10u);
    assert(b.r.cargo_ready && b.r.state==IDLE);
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
    assert(deadline-detected==1100u);
    /* A second bar during the delay cannot count as another station. */
    b.in.black_mask=0x18;
    for(unsigned i=0;i<40;i++) tick(&b);
    b.in.black_mask=0xff;
    for(unsigned i=0;i<5;i++) tick(&b);
    b.in.black_mask=0x30; /* curve/side error must still cause active tracking */
    for(unsigned i=0;i<64;i++) {
        tick(&b);
        assert(b.r.station_pending && b.r.marker_count==1);
        assert(b.r.state==FOLLOW && b.r.body_vx>0 && b.r.body_vy!=0);
        assert(!b.out.tt_left && !b.out.tt_right && !b.out.open_gates);
    }
    assert(b.in.now_ms==detected+1090u);
    tick(&b);
    assert(b.in.now_ms==deadline && b.r.station_pending && b.r.station_extra_active);
    assert(b.r.state==FOLLOW && b.r.body_vy!=0);
    for(unsigned i=0;i<30 && b.r.station_pending;i++)tick(&b);
    assert(b.r.state==APPROACH && !b.r.station_pending && !b.r.station_extra_active);
    assert(b.r.body_vx==0 && !b.out.tt_left && !b.out.tt_right);
    for(unsigned i=0;i<100 && b.r.state!=CARGO_ACTIVE;i++) tick(&b);
    assert(b.r.state==CARGO_ACTIVE && b.r.marker_count==1);
    /* Per-station override and uint32_t wraparound. */
    init(&b);b.r.p.first4_extra_m=0;b.r.p.station_follow_ms[1]=70u;b.r.marker_count=1;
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
    puts("DELAY PASS: 1.1s active curved-line following, duplicate marker lock, braking before cargo, zero/per-station delays, clock wrap, loss/stale/ESTOP protections");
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


static float turn_travel(float scale) {
    Bench b;init(&b);b.r.p.fifth_turn_scale=scale;
    b.r.yaw_rad=0.40f;float start=b.r.yaw_rad;
    b.r.marker_count=5;cargo_begin(&b.r,&b.in);
    assert(b.r.cargo.phase==C_FIFTH_SETTLE);
    for(unsigned i=0;i<328;i++) {
        tick(&b);
        assert(!b.out.enabled && !b.out.tt_right && !b.out.open_gates);
        assert(b.out.tt_left==(i>=7 && i<87 ? LEFT_PUSH_POLARITY :
                               i>=107 && i<307 ? -LEFT_PUSH_POLARITY : 0));
    }
    assert(b.r.cargo.phase==C_TURN);
    assert(fabsf(b.r.cargo.heading-start-FIFTH_TURN_RAD*scale)<0.00001f);
    float peak=0;
    for(unsigned i=0;i<1500 && b.r.cargo.phase==C_TURN;i++) {
        tick(&b);
        assert(b.r.state==CARGO_ACTIVE && b.r.fault==F_NONE);
        assert(fabsf(b.r.body_omega)<=0.3501f && b.r.body_vx==0 && b.r.body_vy==0);
        for(unsigned w=0;w<4;w++) peak=fmaxf(peak,fabsf(b.r.target[w]));
        if(i==30) {
            assert(b.r.target[FL]>0 && b.r.target[RL]>0);
            assert(b.r.target[FR]<0 && b.r.target[RR]<0);
        }
    }
    assert(b.r.cargo.phase==C_SEEK);
    assert(peak>0.08f && peak<=0.095f);
    return -(b.r.yaw_rad-start)*180.0f/3.14159265f;
}
static void corrected_turn(void) {
    /* Calibrate the model from the newly observed 85deg at the R08 setting.
       This verifies the correction math, not the actual robot's final angle. */
    float old_travel=turn_travel(90.0f/130.0f);
    float new_travel=turn_travel(FIFTH_TURN_SCALE);
    float model_degrees=new_travel*85.0f/old_travel;
    assert(model_degrees>89.0f && model_degrees<91.0f);
    printf("TURN PASS: R08 observed 85deg; updated factor model gives %.2fdeg at the same wheel speed\n",(double)model_degrees);
}
static void collection_timing(void) {
    for(unsigned side=LEFT_GATE;side<=RIGHT_GATE;side++) {
        Bench b;init(&b);
        b.r.marker_count=side==LEFT_GATE ? 2 : 1;
        cargo_begin(&b.r,&b.in);
        b.r.cargo.phase=C_OPEN;
        for(unsigned i=10;i<(side==LEFT_GATE?LEFT_OPEN_MS:RIGHT_OPEN_MS);i+=10) {
            tick(&b);
            assert(b.r.cargo.phase==C_OPEN && b.out.open_gates==side);
            assert(!b.out.tt_left && !b.out.tt_right);
        }
        tick(&b);assert(b.r.cargo.phase==C_PUSH);
        while(b.r.cargo.phase==C_PUSH)tick(&b);
        assert(b.r.cargo.phase==C_REVERSE_WAIT && b.out.open_gates==side);
        for(unsigned i=0;i<9;i++) {
            tick(&b);assert(b.r.cargo.phase==C_REVERSE_WAIT);
            assert(b.out.open_gates==side && !b.out.tt_left && !b.out.tt_right);
        }
        tick(&b);assert(b.r.cargo.phase==C_EXTEND && b.out.open_gates==side);
        for(unsigned i=0;i<39;i++){
            tick(&b);assert(b.out.open_gates==side && !b.out.left_us && !b.out.right_us);
            assert(b.out.tt_left || b.out.tt_right);
        }
        tick(&b);assert(b.out.open_gates==0 && b.r.cargo.phase==C_EXTEND);
        for(unsigned ms=410;ms<=(side==LEFT_GATE?1500u:1300u);ms+=10) {
            tick(&b);
            assert((b.out.tt_left!=0 || b.out.tt_right!=0)==(ms<1000));
            assert(!b.out.enabled);
        }
        assert(b.r.cargo.phase==C_CLOSE);
        for(unsigned i=0;i<9;i++){tick(&b);assert(b.r.cargo.phase==C_CLOSE);}
        tick(&b);assert(b.r.cargo.phase==C_RETURN);
    }
    puts("COLLECTION TIMING PASS: independent timed opening; reverse pause100ms with gate open; close after outward400ms; outward total1000ms; final wait100ms");
}

static void exit_protection(void) {
    const CargoPhase phases[]={C_EXIT_FORWARD,C_DROP_RIGHT_OUT,C_FIFTH_LEFT_OUT,C_FIFTH_LEFT_IN,C_DROP_RIGHT_IN};
    for(unsigned mode=0;mode<5;mode++) for(unsigned failure=0;failure<3;failure++) {
        Bench b;init(&b);b.r.marker_count=5;cargo_begin(&b.r,&b.in);
        b.r.cargo.phase=phases[mode];b.r.cargo.heading=0;
        b.in.black_mask=0;
        for(unsigned i=0;i<20;i++)tick(&b);
        assert(b.r.state==CARGO_ACTIVE);
        if(mode==3)assert(!b.out.enabled && b.out.tt_left==LEFT_PUSH_POLARITY && !b.out.tt_right && !b.out.open_gates);
        else if(mode==4)assert(!b.out.enabled && b.out.tt_right==RIGHT_PUSH_POLARITY && !b.out.tt_left && !b.out.open_gates);
        else if(mode==2)assert(!b.out.enabled && b.out.tt_left==-LEFT_PUSH_POLARITY && !b.out.tt_right && !b.out.open_gates);
        else if(mode)assert(!b.out.enabled && b.out.tt_right==-RIGHT_PUSH_POLARITY && !b.out.tt_left && b.out.open_gates==BOTH_GATES);
        else assert(b.r.body_vx>0.10f && b.out.open_gates==BOTH_GATES && !b.out.left_us && !b.out.right_us);
        if(failure==0) {b.in.estop=true;tick(&b);assert(b.r.fault==F_ESTOP);}
        else {
            b.in.now_ms+=10;
            if(failure==1) {b.in.gray_ms=b.in.now_ms-31;}
            else {
                b.in.now_ms=CARGO_MOTION_LIMIT_MS+10u;
                b.r.last_step_ms=b.in.now_ms-10u;b.in.gray_ms=b.in.now_ms;
            }
            robot_step(&b.r,&b.in,&b.out);
            assert(b.r.fault==(failure==1?F_SENSOR_STALE:F_CARGO_TIMEOUT));
        }
        assert(b.r.state==FAULT && !b.out.enabled && !b.out.tt_left && !b.out.tt_right);
    }
    puts("EXIT PASS: fast departure works off-line with doors open and no servo pulses; ESTOP, stale sampling and phase timeout disable motors");
}

static void gate_abort(void) {
    for(int i=0;i<3;i++) {
        Bench b;init(&b);b.r.marker_count=5;cargo_begin(&b.r,&b.in);
        b.r.cargo.phase=C_DROP_OPEN;
        tick(&b);assert(b.out.left_us==1560 && b.out.right_us==1440);
        if(i==0)b.in.estop=true;
        else if(i==1)robot_stop(&b.r);
        else b.in.now_ms+=45;
        tick(&b);
        assert(!b.out.enabled && !b.out.left_us && !b.out.right_us);
        assert(b.r.state==(i==1 ? IDLE : FAULT));
    }
}
/* Replay the same marker through deceleration with each timing profile. */
static float approach_distance(float speed,float advance,float extra,unsigned station,unsigned *delay,unsigned override_ms) {
    Bench b;init(&b);
    b.r.p.cruise_mps=speed;b.r.p.curve_mps=0.075f;
    b.r.p.fifth_advance_m=advance;b.r.p.first4_extra_m=extra;
    if(override_ms)b.r.p.station_follow_ms[station-1]=override_ms;
    b.r.marker_count=station-1;
    for(unsigned i=0;i<120;i++)tick(&b);
    b.in.black_mask=0xff;
    for(unsigned i=0;i<3;i++)tick(&b);
    assert(b.r.marker_count==station && b.r.station_pending);
    uint32_t confirmed=b.in.now_ms;
    float start=b.r.distance_m;
    b.in.black_mask=0x18;
    for(unsigned i=0;i<150 && b.r.station_pending;i++)tick(&b);
    *delay=b.in.now_ms-confirmed;
    assert(b.r.state==APPROACH);
    for(unsigned i=0;i<100 && b.r.state==APPROACH;i++)tick(&b);
    assert(b.r.state==CARGO_ACTIVE && b.r.cargo.phase==(station==5?C_FIFTH_SETTLE:C_SEEK));
    for(unsigned i=0;i<4;i++)assert(fabsf(b.r.measured[i])<0.015f);
    return b.r.distance_m-start;
}
static void earlier_turn(void) {
    unsigned a,b;
    float speeds[]={.075f,.10f,.14f};
    for(unsigned station=1;station<=4;station++) for(unsigned i=0;i<3;i++) {
        float before=approach_distance(speeds[i],.030f,0,station,&a,0);
        float after=approach_distance(speeds[i],.030f,.010f,station,&b,0);
        unsigned old_delay;
        float r18=approach_distance(speeds[i],.030f,.010f,station,&old_delay,800);
        assert(fabsf(after-r18-speeds[i]*.3f)<.002f);
        if(station==1)printf("R18 to R19 %.3fm/s: %u -> %u ms, simulated gain %.2f mm\n",
                             (double)speeds[i],old_delay,b,(double)(after-r18)*1000);
        if(station==1)printf("FIRST FOUR %.3fm/s: %u -> %u ms, simulated gain %.2f mm\n",
                             (double)speeds[i],a,b,(double)(after-before)*1000);
        assert(a==1100 && b>1100 && fabsf(after-before-.010f)<.002f);
    }
    for(unsigned i=0;i<3;i++) {
        float before=approach_distance(speeds[i],0,0,5,&a,0);
        float after=approach_distance(speeds[i],.030f,.010f,5,&b,0);
        unsigned old_delay;
        float previous=approach_distance(speeds[i],.030f,0,5,&old_delay,0);
        assert(old_delay==b && fabsf(previous-after)<1e-6f);
        printf("FIFTH %.3fm/s: brake %u -> %u ms, simulated stop %.1f -> %.1f mm, advance %.1f mm\n",
               (double)speeds[i],a,b,(double)before*1000,(double)after*1000,(double)(before-after)*1000);
        assert(a==800 && b<a && fabsf((before-after)-.030f)<.003f);
    }
}
static void extra_protection(void) {
    for(unsigned failure=0;failure<4;failure++) {
        Bench b;init(&b);
        b.r.marker_count=3;b.r.station_pending=true;
        b.in.now_ms=UINT32_MAX-30u;b.r.started_ms=b.r.last_step_ms=b.in.now_ms;
        b.r.station_deadline_ms=b.in.now_ms+10;
        tick(&b);
        assert(b.r.station_extra_active && b.r.station_pending);
        if(failure==0){b.in.estop=true;tick(&b);assert(b.r.fault==F_ESTOP);}
        if(failure==1){b.in.black_mask=0;tick(&b);assert(b.r.fault==F_LINE_LOST);}
        if(failure==2){
            b.in.now_ms+=10;b.in.gray_ms=b.in.now_ms-31;
            robot_step(&b.r,&b.in,&b.out);assert(b.r.fault==F_SENSOR_STALE);
        }
        if(failure==3){
            for(int i=0;i<85 && b.r.state!=FAULT;i++){
                b.in.now_ms+=10;b.in.gray_ms=b.in.now_ms;b.in.gray_frame++;
                robot_step(&b.r,&b.in,&b.out);
            }
            assert(b.r.fault==F_ENCODER);
        }
        assert(!b.r.station_extra_active && b.r.state==FAULT && !b.out.enabled);
        assert(!b.out.tt_left && !b.out.tt_right && !b.out.left_us && !b.out.right_us);
    }
    puts("EXTRA PASS: station 1-4 stop shift, station 5 unchanged, stop/loss/stale/encoder protections");
}
int main(void) {
    Params p;params_defaults(&p);
    p.tt_push_ms[0]=6000;p.tt_push_ms[1]=6000;assert(params_valid(&p,false));
    p.tt_push_ms[0]=6001;assert(!params_valid(&p,false));
    extra_protection();
    earlier_turn();
    gate_abort();
    collection_timing();
    corrected_turn();
    exit_protection();
    delayed_follow();
    unequal_strokes();
    assert(LEFT_OPEN_US==1560 && RIGHT_OPEN_US==1440 && LEFT_CLOSE_US==1440 && RIGHT_CLOSE_US==1560);
    assert(LEFT_OPEN_MS==1150 && RIGHT_OPEN_MS==1000 && LEFT_CLOSE_MS==1100 && RIGHT_CLOSE_MS==900);
    deployment();
    mission(0);mission(LEFT_GATE);mission(BOTH_GATES);
    puts("SERVO PASS: all five pickups, simultaneous unload, OUT1/2 with PB14 right, OUT3/4 with PB15 left, PB15 1150/1100ms and PB14 1000/900ms, left only final 150ms opening and 200ms closing, quiet startup, ESTOP/manual stop/overrun");
    parking_timeout();
    Bench b;init(&b);
    robot_stop(&b.r);
    assert(cargo_jog(&b.r,RIGHT_GATE,1,100,0));
    for(int i=0;i<102;i++) tick(&b);
    assert(b.out.tt_right==RIGHT_PUSH_POLARITY);
    assert(!b.r.cargo_ready);
    b.in.estop=true;tick(&b);
    assert(b.r.fault==F_ESTOP && !b.out.tt_right && !b.out.enabled);
    puts("CARGO PASS: deployment before drive, interrupted deployment locked, physical left OUT3/4 and right OUT1/2, initial L1.0s/R1.0s; stations 1-4 inward1.0s and return1.0s, fifth left pre-turn retract0.8s wait0.2s outward2.0s rest0.2s, pickup inward2.0s, return0.8s; five markers, no resume bypass, signed return, empirically corrected clockwise turn, 25cm forward, right retract 0.8s, open doors, right outward 3.0s, rest0.2s, 20cm left, keep doors open, fast 30cm forward; per-station distances with IR disconnected, low or high; seek timeout; TT stop");
    return 0;
}

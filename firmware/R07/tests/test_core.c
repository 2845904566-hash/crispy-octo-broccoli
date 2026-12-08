#include "robot.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static unsigned assertions;
#define CHECK(x) do { assertions++;if(!(x)){fprintf(stderr,"FAIL %s:%d: %s\n",__FILE__,__LINE__,#x);return 1;} } while(0)
static Params calibrated(void){Params p;params_defaults(&p);for(unsigned i=0;i<4;i++)p.cpr[i]=1560;p.calibrated=true;return p;}
static void sample(Robot *r,RobotInput *in,RobotOutput *out,uint8_t mask,int count){
    in->now_ms+=10;in->gray_ms=in->now_ms;in->gray_frame++;in->black_mask=mask;
    for(unsigned i=0;i<4;i++)in->encoder_delta[i]=count;
    robot_power_on_tick(r,in);
    robot_step(r,in,out);
}
static void start(Robot *r,RobotInput *in,Params p){
    memset(in,0,sizeof(*in));in->black_mask=0x18;in->gray_frame=1;
    robot_init(r,&p,0);assert(robot_start(r,in));
}
int main(void){
    CHECK(encoder_delta16(4,65530)==10);CHECK(encoder_delta16(65530,4)==-10);
    CHECK(encoder_delta16(32767,0)==32767);CHECK(encoder_delta16(0,32767)==-32767);
    CHECK(encoder_delta16(123,123)==0);
    Params p;params_defaults(&p);CHECK(params_valid(&p,false));CHECK(!params_valid(&p,true));
    p=calibrated();CHECK(params_valid(&p,true));
    Params bad=p;bad.cruise_mps=NAN;CHECK(!params_valid(&bad,false));
    bad=p;bad.encoder_sign[0]=0;CHECK(!params_valid(&bad,false));
    bad=p;bad.cpr[0]=1;CHECK(!params_valid(&bad,true));
    for(unsigned mask=0;mask<256;mask++){
        float e=0;unsigned n=0;bool visible=line_position((uint8_t)mask,0.011f,&e,&n);
        CHECK(visible==(mask!=0));CHECK(n<=8);CHECK(!visible||fabsf(e)<=0.038501f);
    }
    float v[4],x,y,w;
    mecanum_inverse(0.1f,0.03f,0.2f,0.27f,1.0f,v);
    mecanum_forward(v,0.27f,&x,&y,&w);
    CHECK(fabsf(x-0.1f)<0.000001f);CHECK(fabsf(y-0.03f)<0.000001f);CHECK(fabsf(w-0.2f)<0.000001f);
    mecanum_inverse(0.1f,0.3f,1.2f,0.27f,0.2f,v);
    for(unsigned i=0;i<4;i++)CHECK(fabsf(v[i])<=0.200001f);
    mecanum_forward(v,0.27f,&x,&y,&w);CHECK(fabsf(y/x-3)<0.00001f);
    PI pi={0};for(unsigned i=0;i<2000;i++){float d=speed_pi(&pi,&p,0.25f,0,0.01f);CHECK(d<=p.duty_limit);CHECK(fabsf(pi.integral)<0.46f);}
    CHECK(speed_pi(&pi,&p,0,0.1f,0.01f)==0);CHECK(pi.integral==0);
    Robot r;RobotInput in;RobotOutput out;start(&r,&in,p);
    sample(&r,&in,&out,0x18,0);CHECK(out.enabled);CHECK(r.target[0]<=0.003501f);
    /* Left error -> positive lateral speed, no fictitious gyro. */
    sample(&r,&in,&out,0x03,3);CHECK(r.body_vy>0);CHECK(r.body_omega==0);
    robot_stop(&r);CHECK(r.state==IDLE);
    memset(&in,0,sizeof(in));robot_init(&r,&p,0);
    CHECK(!robot_start(&r,&in));in.black_mask=255;CHECK(!robot_start(&r,&in));
    in.black_mask=0x18;in.now_ms=100;CHECK(!robot_start(&r,&in));
    /* Transverse marker: debounce, one event, retain preceding correction. */
    start(&r,&in,p);sample(&r,&in,&out,0x03,3);
    float old_lateral=r.last_lateral;
    sample(&r,&in,&out,255,3);CHECK(r.state==CROSS_MARK);CHECK(r.marker_count==0);CHECK(r.body_vy*old_lateral>0);
    sample(&r,&in,&out,255,3);sample(&r,&in,&out,255,3);CHECK(r.marker_count==1);CHECK(r.marker_event);
    for(unsigned i=0;i<30;i++)sample(&r,&in,&out,255,3);
    CHECK(r.marker_count==1);CHECK(r.state==CROSS_MARK);
    for(unsigned i=0;i<5;i++)sample(&r,&in,&out,0x18,3);
    CHECK(r.state==FOLLOW);CHECK(r.marker_locked);
    for(unsigned i=0;i<100;i++)sample(&r,&in,&out,0x18,8);
    CHECK(!r.marker_locked);
    for(unsigned i=0;i<3;i++)sample(&r,&in,&out,255,3);
    CHECK(r.marker_count==2);
    /* Wide invalid area is bounded; default never waits forever on a black border. */
    start(&r,&in,p);for(unsigned i=0;i<110;i++)sample(&r,&in,&out,255,3);
    CHECK(r.state==FAULT);CHECK(r.fault==F_WIDE_TIMEOUT);CHECK(!out.enabled);
    start(&r,&in,p);for(unsigned i=0;i<55;i++)sample(&r,&in,&out,0,3);
    CHECK(r.state==FAULT);CHECK(r.fault==F_LINE_LOST);CHECK(!out.enabled);
    start(&r,&in,p);in.now_ms=10;in.gray_ms=0;in.gray_frame=1;robot_step(&r,&in,&out);
    in.now_ms=45;robot_step(&r,&in,&out);CHECK(r.fault==F_SENSOR_STALE);
    start(&r,&in,p);in.now_ms=60;in.gray_ms=60;robot_step(&r,&in,&out);CHECK(r.fault==F_TIMING);
    start(&r,&in,p);in.estop=true;sample(&r,&in,&out,0x18,3);CHECK(r.fault==F_ESTOP);CHECK(!out.enabled);
    in.estop=false;sample(&r,&in,&out,0x18,3);CHECK(r.state==FAULT);
    robot_stop(&r);CHECK(!robot_test(&r,4,0.1f,100,in.now_ms));
    CHECK(!robot_test(&r,0,0.3f,100,in.now_ms));CHECK(!robot_test(&r,0,0.1f,3000,in.now_ms));
    CHECK(robot_test(&r,0,0.15f,100,in.now_ms));
    sample(&r,&in,&out,0,0);CHECK(out.enabled);CHECK(out.duty[0]==0.15f);CHECK(out.duty[1]==0);
    for(unsigned i=0;i<12;i++){sample(&r,&in,&out,0,0);}
    CHECK(r.state==IDLE);CHECK(!out.enabled);
    CHECK(robot_drive(&r,0.05f,0,0,100,in.now_ms));
    for(unsigned i=0;i<12;i++){sample(&r,&in,&out,0,0);}
    CHECK(r.state==IDLE);
    start(&r,&in,p);for(unsigned i=0;i<90;i++)sample(&r,&in,&out,0x18,-10);
    CHECK(r.state==FAULT);CHECK(r.fault==F_ENCODER);CHECK(!out.enabled);
    /* Future station stop is a separate opt-in path, not enabled in R01 defaults. */
    p.stop_at_markers=true;start(&r,&in,p);
    for(unsigned i=0;i<3;i++)sample(&r,&in,&out,255,0);
    CHECK(r.marker_count==1);CHECK(r.state==AT_STATION);CHECK(!out.enabled);
    CHECK(robot_resume(&r,in.now_ms));CHECK(r.state==FOLLOW);CHECK(r.marker_locked);
    /* A broad bend or an interrupted full-black sequence must not trigger a station. */
    p.station_pause_ms=3000;
    start(&r,&in,p);
    for(unsigned i=0;i<6;i++)sample(&r,&in,&out,0x3f,0);
    for(unsigned i=0;i<110;i++)sample(&r,&in,&out,0x7f,3);
    CHECK(r.state==FOLLOW && r.body_vx==p.curve_mps && r.body_vy>0 && r.marker_count==0);
    for(unsigned i=0;i<2;i++)sample(&r,&in,&out,UINT8_MAX,0);
    sample(&r,&in,&out,0x7f,0);
    for(unsigned i=0;i<2;i++)sample(&r,&in,&out,UINT8_MAX,0);
    CHECK(r.state==CROSS_MARK && r.marker_count==0);
    sample(&r,&in,&out,UINT8_MAX,0);
    CHECK(r.state==AT_STATION && r.marker_count==1 && !out.enabled);
    uint32_t stopped_at=r.state_ms;
    for(unsigned i=0;i<299;i++)sample(&r,&in,&out,UINT8_MAX,0);
    CHECK(r.state==AT_STATION && !out.enabled);
    sample(&r,&in,&out,UINT8_MAX,0);
    CHECK(in.now_ms-stopped_at==3000 && r.state==CROSS_MARK && out.enabled);
    CHECK(r.marker_locked && r.marker_count==1);
    for(unsigned i=0;i<30;i++)sample(&r,&in,&out,UINT8_MAX,3);
    CHECK(r.marker_count==1);
    for(unsigned i=0;i<100;i++)sample(&r,&in,&out,0x18,8);
    CHECK(!r.marker_locked);
    for(unsigned i=0;i<3;i++)sample(&r,&in,&out,UINT8_MAX,0);
    CHECK(r.marker_count==2);
    for(unsigned i=0;i<30 && r.state==APPROACH;i++)sample(&r,&in,&out,UINT8_MAX,0);
    CHECK(r.state==AT_STATION && !out.enabled);
    for(unsigned i=0;i<301;i++)sample(&r,&in,&out,0,0);
    CHECK(r.state==AT_STATION && !out.enabled);
    sample(&r,&in,&out,0x18,0);
    CHECK(r.state==FOLLOW && out.enabled);

    /* The final marker also dwells, then follows the configured finish distance. */
    p.finish_after_markers=1;
    start(&r,&in,p);
    for(unsigned i=0;i<3;i++)sample(&r,&in,&out,UINT8_MAX,0);
    CHECK(r.state==AT_STATION && r.marker_count==1 && !out.enabled);
    for(unsigned i=0;i<299;i++)sample(&r,&in,&out,UINT8_MAX,0);
    CHECK(r.state==AT_STATION && !out.enabled);
    sample(&r,&in,&out,UINT8_MAX,0);
    CHECK(r.state==APPROACH && r.finishing && out.enabled);
    for(unsigned i=0;i<100 && r.state==APPROACH;i++)sample(&r,&in,&out,0x18,3);
    for(unsigned i=0;i<30 && r.state==APPROACH;i++)sample(&r,&in,&out,0x18,0);
    CHECK(r.state==DONE && !out.enabled && r.marker_count==1);
    p.finish_after_markers=5;

    /* Count all-black across the station dwell and clear on a partial scan
       between motor ticks. No count-based finish even beyond station five. */
    p.finish_after_markers=0;p.finish_black_ms=5000;
    start(&r,&in,p);r.marker_count=5;
    for(unsigned i=0;i<499;i++)sample(&r,&in,&out,UINT8_MAX,3);
    CHECK(r.state!=DONE && r.fault==F_NONE && r.marker_count==6);
    in.gray_frame++;in.gray_ms+=4;in.black_mask=0x7f;robot_observe_gray(&r,&in);
    sample(&r,&in,&out,UINT8_MAX,3);
    for(unsigned i=0;i<499;i++)sample(&r,&in,&out,UINT8_MAX,3);
    CHECK(r.state!=DONE && r.fault==F_NONE);
    sample(&r,&in,&out,UINT8_MAX,3);
    CHECK(r.state==DONE && !out.enabled && r.fault==F_NONE);
    sample(&r,&in,&out,0x18,0);
    CHECK(r.state==DONE && !out.enabled);
    p.finish_black_ms=0;p.finish_after_markers=5;

    /* A single missed sensor is allowed at any position on the fifth bar. */
    p.marker_min_black=7;p.finish_offset_m=0;
    for(unsigned bit=0;bit<8;bit++){
        start(&r,&in,p);r.marker_count=4;
        uint8_t partial=(uint8_t)(UINT8_MAX^(1u<<bit));
        for(unsigned i=0;i<8;i++)sample(&r,&in,&out,0x3f,0);
        sample(&r,&in,&out,partial,0);
        sample(&r,&in,&out,UINT8_MAX,0);
        CHECK(r.marker_count==4 && out.enabled);
        sample(&r,&in,&out,partial,0);
        CHECK(r.state==DONE && r.marker_count==5 && !out.enabled);
        for(unsigned i=0;i<310;i++)sample(&r,&in,&out,0x18,0);
        CHECK(r.state==DONE && !out.enabled);
    }
    p.marker_min_black=8;p.finish_offset_m=0.03f;

    /* Forward-only trim creates a symmetric wheel differential and preserves strafe. */
    Params trim=p;trim.forward_yaw_trim=0.015f;
    robot_init(&r,&trim,0);memset(&in,0,sizeof(in));
    CHECK(robot_drive(&r,0.10f,0,0,1000,0));
    for(unsigned i=0;i<40;i++)sample(&r,&in,&out,0,6);
    CHECK(fabsf(r.target[FL]-0.0985f)<0.00001f && r.target[FL]==r.target[RL]);
    CHECK(fabsf(r.target[FR]-0.1015f)<0.00001f && r.target[FR]==r.target[RR]);
    CHECK(r.yaw_rad<0);
    robot_init(&r,&trim,0);memset(&in,0,sizeof(in));
    CHECK(robot_drive(&r,0,0.05f,0,1000,0));
    for(unsigned i=0;i<20;i++)sample(&r,&in,&out,0,0);
    CHECK(fabsf(r.target[FR]-0.05f)<0.00001f && r.target[FR]==-r.target[FL]);
    /* Positive encoder yaw rate produces negative corrective rotation on a wide pattern. */
    p.yaw_kp=0;p.yaw_kd=0.2f;
    start(&r,&in,p);
    for(unsigned i=0;i<4;i++)in.encoder_delta[i]=(i%2)?5:-5;
    in.now_ms=10;in.gray_ms=10;in.gray_frame++;in.black_mask=UINT8_MAX;
    robot_step(&r,&in,&out);
    CHECK(r.state==CROSS_MARK && r.body_omega<0);

    /* uint32 millisecond wrap does not break timed commands. */
    robot_init(&r,&p,UINT32_MAX-50);memset(&in,0,sizeof(in));in.now_ms=UINT32_MAX-50;
    CHECK(robot_test(&r,0,0.1f,100,in.now_ms));
    for(unsigned i=0;i<12;i++)sample(&r,&in,&out,0,0);
    CHECK(r.state==IDLE);
    /* The three-second boot delay applies to aligned and off-center lines. */
    const uint8_t start_masks[]={0x01,0x18,0x80};
    for(unsigned j=0;j<3;j++){
        robot_init(&r,&p,0);memset(&in,0,sizeof(in));
        robot_arm_power_on_start(&r,0);
        for(unsigned i=0;i<299;i++)sample(&r,&in,&out,start_masks[j],0);
        CHECK(r.state==IDLE && !out.enabled);
        CHECK(!robot_start(&r,&in));
        CHECK(!robot_test(&r,FL,0.1f,500,in.now_ms));
        CHECK(!robot_drive(&r,0.05f,0,0,500,in.now_ms));
        sample(&r,&in,&out,start_masks[j],0);
        CHECK(r.state==FOLLOW && out.enabled && r.started_ms==3000);
        CHECK(j==1 ? r.body_vy==0 : (j==0 ? r.body_vy>0 : r.body_vy<0));
    }
    /* No line, wide black or separated dark spots: do not start. */
    const uint8_t invalid_masks[]={0,0x3f,0xff,0x81};
    for(unsigned j=0;j<4;j++){
        robot_init(&r,&p,0);memset(&in,0,sizeof(in));
        robot_arm_power_on_start(&r,0);
        for(unsigned i=0;i<320;i++)sample(&r,&in,&out,invalid_masks[j],0);
        CHECK(r.state==IDLE && !out.enabled && r.power_on_waiting);
        for(unsigned i=0;i<3;i++)sample(&r,&in,&out,0x60,0);
        CHECK(r.state==IDLE && !out.enabled);
        sample(&r,&in,&out,0x60,0);
        CHECK(r.state==FOLLOW && out.enabled);
    }
    /* A stale or skipped frame invalidates tentative line detection. */
    robot_init(&r,&p,0);memset(&in,0,sizeof(in));
    robot_arm_power_on_start(&r,0);
    for(unsigned i=0;i<300;i++)sample(&r,&in,&out,0,0);
    for(unsigned i=0;i<3;i++)sample(&r,&in,&out,0x18,0);
    in.now_ms+=40;
    robot_power_on_tick(&r,&in);
    CHECK(r.power_on_valid_frames==0);
    for(unsigned i=0;i<3;i++)sample(&r,&in,&out,0x18,0);
    in.gray_frame++;
    for(unsigned i=0;i<3;i++)sample(&r,&in,&out,0x18,0);
    CHECK(r.state==IDLE && !out.enabled);
    sample(&r,&in,&out,0x18,0);
    CHECK(r.state==FOLLOW && out.enabled);
    /* Stop during the delay cancels the automatic start. */
    robot_init(&r,&p,0);memset(&in,0,sizeof(in));
    robot_arm_power_on_start(&r,0);
    sample(&r,&in,&out,0x18,0);
    robot_stop(&r);
    for(unsigned i=1;i<500;i++)sample(&r,&in,&out,0x18,0);
    CHECK(r.state==IDLE && !out.enabled && !r.power_on_waiting);
    printf("PASS %u core assertions\n",assertions);return 0;
}

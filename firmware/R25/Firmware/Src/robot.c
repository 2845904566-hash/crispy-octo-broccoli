#include "robot.h"
#include <math.h>
#include <string.h>
#define PI_F 3.14159265358979323846f
static bool moving(RobotState s){return s==FOLLOW||s==SEARCH||s==CROSS_MARK||s==MANUAL||s==TEST_WHEEL||s==APPROACH||s==CARGO_ACTIVE;}
static void clear_control(Robot *r) {
    memset(r->pi,0,sizeof(r->pi));memset(r->target,0,sizeof(r->target));
    memset(r->previous_target,0,sizeof(r->previous_target));
    memset(r->encoder_bad_ms,0,sizeof(r->encoder_bad_ms));
    r->body_vx=0;r->body_vy=0;r->body_omega=0;
}
void robot_init(Robot *r,const Params *p,uint32_t now) {
    memset(r,0,sizeof(*r));r->p=*p;r->last_step_ms=now;r->state=IDLE;r->search_side=1;
}
void robot_arm_power_on_start(Robot *r,uint32_t now) {
    r->power_on_waiting = true;
    r->power_on_valid_frames = 0;
    r->power_on_deadline_ms = now + ROBOT_POWER_ON_WAIT_MS;
}
static void disarm_power_on_start(Robot *r) {
    r->station_extra_active = false;
    r->station_pending = false;
    r->station_deadline_ms = 0;
    r->power_on_waiting = false;
    r->power_on_valid_frames = 0;
    r->power_on_deadline_ms = 0;
}
void robot_stop(Robot *r){disarm_power_on_start(r);r->state=IDLE;r->fault=F_NONE;clear_control(r);}
void robot_fault(Robot *r,Fault f){disarm_power_on_start(r);r->state=FAULT;r->fault=f;clear_control(r);}

/* A single group of adjacent dark sensors can be anywhere across the array. */
static bool startup_line_visible(uint8_t mask,uint8_t wide_count) {
    if (mask == 0) return false;
    while ((mask & 1u) == 0) mask >>= 1;
    unsigned count = 0;
    while (mask & 1u) {
        count++;
        mask >>= 1;
    }
    return mask == 0 && count < wide_count;
}

void robot_power_on_tick(Robot *r,const RobotInput *in) {
    if (!r->power_on_waiting) return;
    if (in->estop || r->state != IDLE) {
        disarm_power_on_start(r);
        return;
    }
    if (in->gray_frame == 0 || in->now_ms - in->gray_ms > 30u) {
        r->power_on_valid_frames = 0;
        return;
    }
    if (in->gray_frame == r->last_gray_frame) return;

    /* Gray frames arrive about every 8 ms. A missed frame or a longer
       sampling gap cannot count as continuous observation of the line. */
    const bool consecutive = in->gray_frame - r->last_gray_frame == 1u &&
                             in->gray_ms - r->last_line_ms <= 20u;
    r->last_gray_frame = in->gray_frame;
    r->last_line_ms = in->gray_ms;
    if (!consecutive) r->power_on_valid_frames = 0;
    if (!startup_line_visible(in->black_mask,r->p.wide_count)) {
        r->power_on_valid_frames = 0;
        return;
    }
    if (r->power_on_valid_frames < ROBOT_START_LINE_FRAMES) {
        r->power_on_valid_frames++;
    }
    if (r->power_on_valid_frames >= ROBOT_START_LINE_FRAMES &&
        (int32_t)(in->now_ms - r->power_on_deadline_ms) >= 0) {
        disarm_power_on_start(r);
        (void)robot_start(r,in);
    }
}
bool robot_start(Robot *r,const RobotInput *in) {
    if((r->cargo_enabled&&!r->cargo_ready)||r->power_on_waiting||r->state!=IDLE||in->estop||!params_valid(&r->p,true)||
       in->now_ms-in->gray_ms>30u)return false;
    unsigned n=0;float e=0;
    if(!line_position(in->black_mask,r->p.sensor_pitch_m,&e,&n)||n>=r->p.wide_count)return false;
    clear_control(r);r->state=FOLLOW;r->started_ms=in->now_ms;r->state_ms=in->now_ms;
    r->distance_m=0;r->yaw_rad=0;r->heading_ref=0;r->marker_count=0;
    r->station_pending=false;r->station_deadline_ms=0;
    r->marker_locked=false;r->marker_distance= -1;r->marker_frames=0;r->clear_frames=0;
    r->have_line=true;r->last_normal_ms=in->now_ms;r->error_m=e;r->error_filtered=e;
    r->finishing=false;r->observing_black=false;
    r->derivative=0;r->line_initialized=true;r->last_gray_frame=in->gray_frame;
    r->last_line_ms=in->gray_ms;r->last_forward=r->p.cruise_mps;
    r->last_turn=0;r->last_lateral=0;r->search_side=e<0?-1.0f:1.0f;
    return true;
}
bool robot_drive(Robot *r,float x,float y,float w,uint32_t duration,uint32_t now) {
    if((r->cargo_enabled&&!r->cargo_ready)||r->power_on_waiting||r->state!=IDLE||!params_valid(&r->p,true)||!isfinite(x)||!isfinite(y)||!isfinite(w)||
       fabsf(x)>0.15f||fabsf(y)>0.15f||fabsf(w)>1||duration<50||duration>3000)return false;
    clear_control(r);r->manual_vx=x;r->manual_vy=y;r->manual_omega=w;
    r->state=MANUAL;r->started_ms=now;r->command_deadline_ms=now+duration;return true;
}
bool robot_test(Robot *r,unsigned wheel,float duty,uint32_t duration,uint32_t now) {
    if((r->cargo_enabled&&!r->cargo_ready)||r->power_on_waiting||r->state!=IDLE||wheel>=4||!isfinite(duty)||fabsf(duty)>0.25f||
       duration<50||duration>2000)return false;
    clear_control(r);r->state=TEST_WHEEL;r->test_index=(uint8_t)wheel;
    r->test_duty=duty;r->command_deadline_ms=now+duration;return true;
}
static bool finish_marker_reached(const Robot *r) {
    return r->p.finish_after_markers!=0u && r->marker_count>=r->p.finish_after_markers;
}
bool robot_resume(Robot *r,uint32_t now) {
    if(r->cargo_enabled||r->state!=AT_STATION)return false;
    r->state=FOLLOW;r->state_ms=now;r->started_ms=now;clear_control(r);
    if(finish_marker_reached(r)) {
        r->finishing=true;
        r->approach_goal=r->marker_distance+r->p.finish_offset_m;
        r->state=APPROACH;
    }
    return true;
}
static void marker_sample(Robot *r,unsigned black_count,bool wide,uint32_t now) {
    if(r->cargo_enabled && (r->station_pending || r->state==APPROACH))return;
    bool candidate=black_count>=r->p.marker_min_black;
    if(!candidate)r->marker_frames=0;
    else if(r->marker_frames<r->p.marker_confirm_frames)r->marker_frames++;
    if(wide||candidate) {
        r->clear_frames=0;
        if(!r->marker_locked&&r->marker_frames>=r->p.marker_confirm_frames) {
            r->marker_locked=true;r->marker_count++;r->marker_event=true;r->marker_distance=r->distance_m;
            if(r->cargo_enabled) {
                if(r->marker_count>STATIONS) {robot_fault(r,F_BAD_PARAM);return;}
                r->finishing=false;r->station_clear_ir=0;
                r->station_extra_active=false;
                r->station_pending=true;
                r->station_deadline_ms=now+r->p.station_follow_ms[r->marker_count-1u];
            } else if(finish_marker_reached(r)&&(!r->p.stop_at_markers||r->p.station_pause_ms==0u||r->p.finish_offset_m==0.0f)) {
                r->finishing=true;r->approach_goal=r->distance_m+r->p.finish_offset_m;
                r->state=APPROACH;r->state_ms=now;
            } else if(r->p.stop_at_markers) {
                unsigned station=(unsigned)(r->marker_count-1u);
                r->approach_goal=r->distance_m+(station<STATIONS?r->p.station_offset_m[station]:0);
                r->state=APPROACH;r->state_ms=now;
            }
        }
    } else {
        if(r->clear_frames<255)r->clear_frames++;
        if(r->clear_frames>=5&&r->distance_m-r->marker_distance>=0.08f)r->marker_locked=false;
    }
}
/* Estimate how much further the original timer would carry the chassis.
   Brake earlier at station five, retaining the same ramp and stop check.
   vx is filtered forward odometry, not the lateral or wheel speed. */
static bool brake_due(const Robot *r,uint32_t now,float vx) {
    if(!r->station_pending)return false;
    int32_t remaining_ms=(int32_t)(r->station_deadline_ms-now);
    if(remaining_ms<=0)return true;
    if(r->marker_count!=STATIONS || r->p.fifth_advance_m<=0)return false;
    float speed=clampf(vx,r->p.curve_mps,r->p.cruise_mps);
    return (float)remaining_ms*0.001f*speed<=r->p.fifth_advance_m;
}
/* Called for every completed scan, including scans between motor updates. */
void robot_observe_gray(Robot *r,const RobotInput *in) {
    if(in->gray_frame==r->observed_frame)return;
    if(!r->observing_black || in->gray_frame-r->observed_frame!=1u ||
       in->gray_ms-r->observed_ms>20u)r->black_since_ms=in->gray_ms;
    r->observing_black=in->black_mask==UINT8_MAX;
    r->observed_ms=in->gray_ms;
    r->observed_frame=in->gray_frame;
}
void robot_step(Robot *r,const RobotInput *in,RobotOutput *out) {
    memset(out,0,sizeof(*out));r->marker_event=false;
    uint32_t elapsed=in->now_ms-r->last_step_ms;r->last_step_ms=in->now_ms;
    if(in->estop){robot_fault(r,F_ESTOP);return;}
    if(elapsed==0)return;
    if(elapsed>40u&&moving(r->state)){robot_fault(r,F_TIMING);return;}
    float dt=(float)elapsed*0.001f;
    if(!params_valid(&r->p,false)){robot_fault(r,F_BAD_PARAM);return;}
    for(unsigned i=0;i<4;i++) {
        float measured=0;
        if(r->p.cpr[i]>0)
            measured=(float)in->encoder_delta[i]*(float)r->p.encoder_sign[i]*PI_F*r->p.wheel_diameter_m/(r->p.cpr[i]*dt);
        r->measured[i]+=0.40f*(measured-r->measured[i]);
        if(moving(r->state)&&r->state!=TEST_WHEEL&&fabsf(measured)>1.8f){robot_fault(r,F_ENCODER);return;}
    }
    float vx=0,vy=0,omega=0;
    const float half_span=(r->p.wheelbase_m+r->p.track_m)*0.5f;
    mecanum_forward(r->measured,half_span,&vx,&vy,&omega);
    /* Encoder yaw includes the wheel differential used to counter forward drift. */
    omega-=r->p.forward_yaw_trim*vx/half_span;
    if(moving(r->state)) {r->distance_m+=fmaxf(vx,0)*dt;r->yaw_rad+=omega*dt;}
    if(r->state==IDLE||r->state==FAULT)return;
    if(r->state==DONE)return;
    robot_observe_gray(r,in);
    if(!r->cargo_enabled && r->p.finish_black_ms && r->state!=MANUAL && r->state!=TEST_WHEEL &&
       r->observing_black && in->now_ms-in->gray_ms<=30u &&
       r->observed_ms-r->black_since_ms>=r->p.finish_black_ms) {
        r->state=DONE;
        clear_control(r);
        return;
    }
    if(r->cargo_enabled && r->state==APPROACH) r->station_clear_ir |= (uint8_t)(~in->ir_mask)&BOTH_GATES;
    if(r->state==AT_STATION && r->cargo_enabled) cargo_begin(r,in);
    if(r->state==AT_STATION) {
        if(r->p.station_pause_ms==0u||in->now_ms-r->state_ms<r->p.station_pause_ms||
           in->gray_frame==0u||in->now_ms-in->gray_ms>30u||in->black_mask==0u)return;
        (void)robot_resume(r,in->now_ms);
    }
    if(r->state==TEST_WHEEL) {
        if((int32_t)(in->now_ms-r->command_deadline_ms)>=0){robot_stop(r);return;}
        out->enabled=true;out->duty[r->test_index]=r->test_duty;return;
    }
    if(!params_valid(&r->p,true)){robot_fault(r,F_BAD_PARAM);return;}
    if(r->state==MANUAL) {
        if((int32_t)(in->now_ms-r->command_deadline_ms)>=0){robot_stop(r);return;}
        r->body_vx=r->manual_vx;r->body_vy=r->manual_vy;r->body_omega=r->manual_omega;
    } else if(r->state==CARGO_ACTIVE) {
        if(!r->cargo.preparing && in->now_ms-in->gray_ms>30u){robot_fault(r,F_SENSOR_STALE);return;}
        if(!cargo_step(r,in,out,vx,vy,omega,elapsed))return;
    } else {
        if(in->now_ms-r->started_ms>r->p.run_timeout_ms){robot_fault(r,F_RUN_TIMEOUT);return;}
        if(in->now_ms-in->gray_ms>30u){robot_fault(r,F_SENSOR_STALE);return;}
        unsigned n=0;float e=0;
        bool visible=line_position(in->black_mask,r->p.sensor_pitch_m,&e,&n);
        bool wide=n>=r->p.wide_count;
        bool all_black=in->black_mask==UINT8_MAX;
        float heading_command=r->p.yaw_kp*(r->heading_ref-r->yaw_rad)-r->p.yaw_kd*omega;
        if(in->gray_frame!=r->last_gray_frame) {
            r->last_gray_frame=in->gray_frame;
            marker_sample(r,n,wide,in->now_ms);
            if(visible&&!all_black) {
                float old=r->error_filtered;
                r->error_m=e;
                r->error_filtered+=0.55f*(e-r->error_filtered);
                float sample_dt=clampf((float)(in->gray_ms-r->last_line_ms)*0.001f,0.008f,0.05f);
                r->derivative=0.65f*r->derivative+0.35f*clampf((r->error_filtered-old)/sample_dt,-1,1);
                r->last_line_ms=in->gray_ms;
                if(fabsf(e)>0.003f)r->search_side=e>0?1.0f:-1.0f;
                r->have_line=true;r->last_normal_ms=in->now_ms;
            }
        }
        if(r->state==FAULT)return;
        if(brake_due(r,in->now_ms,vx)) {
            if(!visible) {robot_fault(r,F_LINE_LOST);return;}
            /* Extend active following, without a stop/restart or a return
               manoeuvre. Zero timer is the existing immediate-stop override. */
            if(!r->station_extra_active && r->marker_count>=1 && r->marker_count<=4 &&
               r->p.station_follow_ms[r->marker_count-1u] && r->p.first4_extra_m>0) {
                r->station_extra_start_m=r->distance_m;
                r->station_extra_active=true;
            }
            if(!r->station_extra_active ||
               r->distance_m-r->station_extra_start_m>=r->p.first4_extra_m) {
                r->station_pending=false;
                r->station_extra_active=false;
                r->approach_goal=r->distance_m;
                r->state=APPROACH;r->state_ms=in->now_ms;
            } else if(in->now_ms-r->station_deadline_ms >=
                      250u+(uint32_t)(r->p.first4_extra_m*50000.0f)) {
                /* Allow 250 ms plus travel at 2 cm/s. No blind pickup. */
                robot_fault(r,F_ENCODER);return;
            }
        }
        if(r->state==APPROACH) {
            float remain=r->approach_goal-r->distance_m;
            if(remain<=0.003f) {
                float peak=0;for(unsigned i=0;i<4;i++)peak=fmaxf(peak,fabsf(r->measured[i]));
                if(peak<0.015f) {
                    r->state=r->finishing?DONE:AT_STATION;
                    if(r->cargo_enabled) cargo_begin(r,in);
                    r->state_ms=in->now_ms;
                    clear_control(r);
                    return;
                }
                r->body_vx=0;r->body_vy=0;r->body_omega=0;
            } else {
                r->body_vx=fminf(0.04f,sqrtf(2*0.15f*remain));
                r->body_vy=0;r->body_omega=0;
            }
        } else if(all_black) {
            if(r->state!=CROSS_MARK){r->state=CROSS_MARK;r->state_ms=in->now_ms;}
            if(!r->p.finish_black_ms && in->now_ms-r->state_ms>r->p.wide_timeout_ms){robot_fault(r,F_WIDE_TIMEOUT);return;}
            /* At a transverse bar, the centroid becomes zero even on a curve.
               Keep the previous correction instead of suddenly steering straight. */
            r->body_vx=r->p.curve_mps;
            float ratio=r->p.curve_mps/fmaxf(r->last_forward,0.02f);
            r->body_vy=r->last_lateral*ratio;
            r->body_omega=r->p.track_mode==MODE_LATERAL?
                clampf(heading_command,-0.6f,0.6f):r->last_turn*ratio;
        } else if(!visible) {
            if(r->state!=SEARCH){r->state=SEARCH;r->state_ms=in->now_ms;}
            if(in->now_ms-r->state_ms>r->p.lost_search_ms){robot_fault(r,F_LINE_LOST);return;}
            r->body_vx=0.02f;
            r->body_vy=r->p.track_mode==MODE_LATERAL?0.035f*r->search_side:0;
            r->body_omega=r->p.track_mode==MODE_STEER?0.4f*r->search_side:
                clampf(heading_command,-0.5f,0.5f);
        } else {
            if(r->state==SEARCH||r->state==CROSS_MARK){r->derivative=0;}
            r->state=FOLLOW;
            float severity=clampf(fabsf(r->error_filtered)/0.03f,0,1);
            r->body_vx=wide?r->p.curve_mps:
                r->p.cruise_mps-(r->p.cruise_mps-r->p.curve_mps)*severity;
            if(r->p.track_mode==MODE_STEER) {
                r->body_vy=0;
                r->body_omega=clampf(r->p.steer_kp*r->error_filtered+r->p.steer_kd*r->derivative,
                                   -r->p.omega_limit,r->p.omega_limit);
            } else {
                r->body_vy=clampf(r->p.lateral_kp*r->error_filtered+r->p.lateral_kd*r->derivative,-0.12f,0.12f);
                r->body_omega=clampf(heading_command,-0.6f,0.6f);
            }
            r->last_turn=r->body_omega;r->last_lateral=r->body_vy;r->last_forward=r->body_vx;
        }
    }
    float requested[4];
    const float wheel_omega=r->body_omega+r->p.forward_yaw_trim*r->body_vx/half_span;
    mecanum_inverse(r->body_vx,r->body_vy,wheel_omega,half_span,r->p.wheel_limit_mps,requested);
    out->enabled=true;
    for(unsigned i=0;i<4;i++) {
        float change=r->p.accel_mps2*dt;
        r->target[i]=r->previous_target[i]+clampf(requested[i]-r->previous_target[i],-change,change);
        r->previous_target[i]=r->target[i];
        out->duty[i]=speed_pi(&r->pi[i],&r->p,r->target[i],r->measured[i],dt);
        bool reversed=r->target[i]*r->measured[i]<-0.001f;
        bool stalled=fabsf(r->target[i])>0.025f&&fabsf(r->measured[i])<0.003f&&fabsf(out->duty[i])>0.18f;
        r->encoder_bad_ms[i]=(reversed||stalled)?r->encoder_bad_ms[i]+elapsed:0;
        if(r->encoder_bad_ms[i]>700u){robot_fault(r,F_ENCODER);memset(out,0,sizeof(*out));return;}
    }
}
const char *state_name(RobotState s) {
    static const char *const a[]={"IDLE","FOLLOW","SEARCH","CROSS","MANUAL","TEST","APPROACH","AT_STATION","DONE","FAULT","CARGO"};
    return s<=CARGO_ACTIVE?a[s]:"UNKNOWN";
}
const char *fault_name(Fault f) {
    static const char *const a[]={"NONE","ESTOP","CONTROL_OVERRUN","GRAY_STALE","LINE_LOST","WIDE_TIMEOUT","ENCODER_OR_STALL","RUN_TIMEOUT","BAD_PARAM","IR_MISSING","CARGO_TIMEOUT"};
    return f<=F_CARGO_TIMEOUT?a[f]:"UNKNOWN";
}

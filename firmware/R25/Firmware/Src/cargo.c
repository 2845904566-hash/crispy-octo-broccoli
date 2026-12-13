#include "robot.h"
#include <math.h>
#include <string.h>
_Static_assert(FIFTH_LEFT_IN_MS>=50u && FIFTH_LEFT_IN_MS<=CARGO_TT_LIMIT_MS &&
               DROP_RIGHT_IN_MS>=50u && DROP_RIGHT_IN_MS<=CARGO_TT_LIMIT_MS,"TT retract time");
_Static_assert(FIFTH_LEFT_OUT_MS>0 && FIFTH_LEFT_OUT_MS<=CARGO_TT_LIMIT_MS &&
               DROP_RIGHT_OUT_MS>0 && DROP_RIGHT_OUT_MS<=CARGO_TT_LIMIT_MS &&
               FIFTH_PUSH_MS>=50u && FIFTH_PUSH_MS<=CARGO_TT_LIMIT_MS &&
               FIFTH_EXTEND_MS>=50u && FIFTH_EXTEND_MS<=CARGO_TT_LIMIT_MS,"extra TT timing");
_Static_assert(PUSH_DUTY_PERCENT>0 && PUSH_DUTY_PERCENT<=100,"TT PWM range");
_Static_assert((LEFT_PUSH_POLARITY==1 || LEFT_PUSH_POLARITY==-1) &&
               (RIGHT_PUSH_POLARITY==1 || RIGHT_PUSH_POLARITY==-1),"TT polarity");
static uint32_t gate_ms(uint8_t side, bool closing) {
    if(side==LEFT_GATE) return closing ? LEFT_CLOSE_MS : LEFT_OPEN_MS;
    if(side==RIGHT_GATE) return closing ? RIGHT_CLOSE_MS : RIGHT_OPEN_MS;
    return closing ? BOTH_CLOSE_MS : BOTH_OPEN_MS;
}
/* Logical open_gates describes which doors are meant to be open.
   Only these finite windows may energize PB14 or PB15. */
static void drive_gates(RobotOutput *out,uint8_t side,bool closing,uint32_t age) {
    if((side & LEFT_GATE) && age<gate_ms(LEFT_GATE,closing))
        out->left_us=closing ? LEFT_CLOSE_US : LEFT_OPEN_US;
    if((side & RIGHT_GATE) && age<gate_ms(RIGHT_GATE,closing))
        out->right_us=closing ? RIGHT_CLOSE_US : RIGHT_OPEN_US;
}
static void enter(Cargo *c, CargoPhase next, uint32_t now) {
    c->phase = next;
    c->since = now;
    c->quiet_ms = 0;
}
bool cargo_prepare(Robot *r,uint32_t now,bool auto_follow) {
    if (r->state!=IDLE || !r->cargo_enabled || r->power_on_waiting) return false;
    memset(&r->cargo,0,sizeof(r->cargo));
    r->cargo_ready=false;
    r->cargo.preparing=true;
    r->cargo.auto_follow=auto_follow;
    enter(&r->cargo,C_PREP_WAIT,now);
    r->state=CARGO_ACTIVE;
    return true;
}
void cargo_begin(Robot *r, const RobotInput *in) {
    Cargo *c = &r->cargo;
    memset(c, 0, sizeof(*c));
    bool fifth = r->marker_count == 5;
    c->side = fifth || r->marker_count % 2 == 0 ? LEFT_GATE : RIGHT_GATE;
    c->heading = r->heading_ref;
    enter(c, fifth ? C_FIFTH_SETTLE : C_SEEK, in->now_ms);
    r->state = CARGO_ACTIVE;
}
static bool settled(Cargo *c, const Robot *r, uint32_t dt_ms) {
    for (unsigned i=0; i<WHEELS; ++i) {
        if (fabsf(r->measured[i]) >= 0.012f) {
            c->quiet_ms = 0;
            return false;
        }
    }
    c->quiet_ms += dt_ms;
    return c->quiet_ms >= 80u;
}
static float travel_speed_limit(float remaining, float maximum) {
    return fminf(maximum, sqrtf(0.20f * fmaxf(remaining,0)));
}
static float travel_speed(float remaining) {
    return travel_speed_limit(remaining,CARGO_TRAVEL_MPS);
}
static void run_tt(RobotOutput *out, uint8_t side, int direction) {
    if (side & LEFT_GATE) out->tt_left = direction * LEFT_PUSH_POLARITY;
    if (side & RIGHT_GATE) out->tt_right = direction * RIGHT_PUSH_POLARITY;
}
bool cargo_jog(Robot *r, uint8_t side, int direction, uint32_t ms, uint32_t now) {
    if (r->state != IDLE || r->power_on_waiting || ms < 50 || ms > 500 ||
        (side != LEFT_GATE && side != RIGHT_GATE) || direction < -1 || direction > 1) return false;
    r->cargo_ready=false;
    memset(&r->cargo, 0, sizeof(r->cargo));
    r->cargo.side=side;
    r->cargo.jog_direction=(int8_t)direction;
    r->cargo.jog_ms=ms;
    enter(&r->cargo, C_JOG, now);
    r->state=CARGO_ACTIVE;
    return true;
}
/* Return true only when wheel PI must run. Stationary mechanism actions
   sleep across control ticks with all four wheel drivers in standby. */
static bool advance_phase(Robot *r, const RobotInput *in, RobotOutput *out,
                float vx, float vy, float omega, uint32_t dt_ms) {
    Cargo *c=&r->cargo;
    uint32_t age=in->now_ms-c->since;
    float dt=0.001f*(float)dt_ms;
    float angle_error=c->heading-r->yaw_rad;
    float correction=clampf(2.0f*angle_error-0.12f*omega,-0.35f,0.35f);
    r->body_vx=r->body_vy=r->body_omega=0;
    if (age > CARGO_MOTION_LIMIT_MS) {robot_fault(r,F_CARGO_TIMEOUT);return false;}
    if (c->phase != C_TURN && c->phase != C_FIFTH_SETTLE &&
        c->phase != C_FIFTH_LEFT_IN && c->phase != C_FIFTH_REVERSE_WAIT &&
        c->phase != C_FIFTH_LEFT_OUT && c->phase != C_FIFTH_OUT_SETTLE) {
        c->forward+=vx*dt;
        c->left+=vy*dt;
    }
    switch(c->phase) {
    case C_PREP_WAIT:
        if (age>=ROBOT_POWER_ON_WAIT_MS) {
            enter(c,C_PREP_EXTEND,in->now_ms);
            run_tt(out,BOTH_GATES,-1);
        }
        break;
    case C_PREP_EXTEND:
        if (age>=r->p.tt_initial_ms[0] && age>=r->p.tt_initial_ms[1]) {
            bool automatic=c->auto_follow;
            c->preparing=false;
            r->cargo_ready=true;
            r->state=IDLE;
            if (automatic) {
                robot_arm_power_on_start(r,in->now_ms);
                r->power_on_deadline_ms=in->now_ms;
            }
        } else {
            if(age<r->p.tt_initial_ms[0]) run_tt(out,LEFT_GATE,-1);
            if(age<r->p.tt_initial_ms[1]) run_tt(out,RIGHT_GATE,-1);
        }
        break;
    case C_FIFTH_SETTLE:
        if (settled(c,r,dt_ms)) {
            r->cargo_ready=false;
            enter(c,C_FIFTH_LEFT_IN,in->now_ms);
            run_tt(out,LEFT_GATE,1);
        }
        break;
    case C_FIFTH_LEFT_IN:
        if (age>=FIFTH_LEFT_IN_MS) enter(c,C_FIFTH_REVERSE_WAIT,in->now_ms);
        else run_tt(out,LEFT_GATE,1);
        break;
    case C_FIFTH_REVERSE_WAIT:
        if (age>=FIFTH_REVERSE_WAIT_MS) {
            enter(c,C_FIFTH_LEFT_OUT,in->now_ms);
            run_tt(out,LEFT_GATE,-1);
        }
        break;
    case C_FIFTH_LEFT_OUT:
        if (age>=FIFTH_LEFT_OUT_MS) enter(c,C_FIFTH_OUT_SETTLE,in->now_ms);
        else run_tt(out,LEFT_GATE,-1);
        break;
    case C_FIFTH_OUT_SETTLE:
        if (age>=FIFTH_OUT_SETTLE_MS) {
            /* Start the turn from the actual heading, with both rods off. */
            c->heading=r->yaw_rad+FIFTH_TURN_RAD*r->p.fifth_turn_scale;
            enter(c,C_TURN,in->now_ms);
        }
        break;
    case C_TURN:
        if (fabsf(angle_error) > 0.025f) {
            r->body_omega=copysignf(clampf(1.6f*fabsf(angle_error),0.06f,r->p.fifth_turn_max_rps),angle_error);
            c->quiet_ms=0;
        } else if (settled(c,r,dt_ms)) {
            enter(c,C_SEEK,in->now_ms);
        }
        return true;
    case C_SEEK: {
        if (r->marker_count<1 || r->marker_count>STATIONS) {
            robot_fault(r,F_BAD_PARAM);
            return false;
        }
        float goal=r->p.station_offset_m[r->marker_count-1u];
        float remaining=goal-c->forward;
        if (fabsf(remaining)>0.003f) {
            r->body_vx=copysignf(travel_speed(fabsf(remaining)),remaining);
            r->body_omega=correction;
        } else enter(c,C_SETTLE,in->now_ms);
        return true;
    }
    case C_SETTLE:
        if (settled(c,r,dt_ms)) {
            c->pickup_travel=c->forward;
            enter(c,C_TRIM,in->now_ms);
        }
        return true;
    case C_TRIM: {
        float trim=c->side==LEFT_GATE ? r->p.left_trim_m : r->p.right_trim_m;
        float remaining=c->pickup_travel+trim-c->forward;
        if (fabsf(remaining)>0.003f) {
            r->body_vx=copysignf(travel_speed(fabsf(remaining)),remaining);
            r->body_omega=correction;
            c->quiet_ms=0;
        } else if (settled(c,r,dt_ms)) enter(c,C_OPEN,in->now_ms);
        return true;
    }
    case C_OPEN:
        out->open_gates=c->side;
        if (age>=gate_ms(c->side,false)) {
            r->cargo_ready=false;
            enter(c,C_PUSH,in->now_ms);
            run_tt(out,c->side,1);
        }
        break;
    case C_PUSH: case C_EXTEND: {
        bool reverse=c->phase==C_EXTEND;
        unsigned index=c->side==LEFT_GATE ? 0u : 1u;
        uint32_t duration=reverse ? r->p.tt_extend_ms[index] : r->p.tt_push_ms[index];
        if (r->marker_count==5 && c->side==LEFT_GATE)
            duration=reverse ? FIFTH_EXTEND_MS : FIFTH_PUSH_MS;
        if (duration==0 || duration>CARGO_TT_LIMIT_MS) {robot_fault(r,F_BAD_PARAM);return false;}
        out->open_gates=(!reverse || age<PICKUP_CLOSE_AFTER_OUT_MS) ? c->side : 0;
        if (age>=duration) {
            /* A shortened TT stroke must not truncate the close pulse. */
            if(reverse && age<PICKUP_CLOSE_AFTER_OUT_MS+gate_ms(c->side,true)) break;
            if (reverse) r->cargo_ready=true;
            enter(c,reverse ? C_CLOSE : C_REVERSE_WAIT,in->now_ms);
        }
        else run_tt(out,c->side,reverse ? -1 : 1);
        break;
    }
    case C_CAPTURE_CLOSE: /* retained phase number; no longer closes before return */
        out->open_gates=c->side;
        enter(c,C_REVERSE_WAIT,in->now_ms);
        break;
    case C_REVERSE_WAIT:
        out->open_gates=c->side;
        if (age>=PICKUP_REVERSE_WAIT_MS) {
            enter(c,C_EXTEND,in->now_ms);
            run_tt(out,c->side,-1);
        }
        break;
    case C_CLOSE:
        if (age>=PICKUP_FINAL_WAIT_MS) {
            if (r->marker_count==5) {c->forward=0;enter(c,C_DROP_FORWARD,in->now_ms);}
            else enter(c,C_RETURN,in->now_ms);
        }
        break;
    case C_RETURN:
        if (fabsf(c->forward)>0.003f) {
            r->body_vx=-copysignf(travel_speed(fabsf(c->forward)),c->forward);
            r->body_omega=correction;
            c->quiet_ms=0;
        }
        else if (settled(c,r,dt_ms)) enter(c,C_LINE,in->now_ms);
        return true;
    case C_LINE:
        if (in->black_mask && in->gray_frame && in->now_ms-in->gray_ms<=30u) {
            r->state=FOLLOW;r->started_ms=r->state_ms=in->now_ms;
            r->marker_locked=true;r->marker_distance=r->distance_m;
            r->clear_frames=r->marker_frames=0;r->derivative=0;
            r->last_gray_frame=in->gray_frame;r->last_line_ms=in->gray_ms;
        } else if (age>500u) robot_fault(r,F_LINE_LOST);
        break;
    case C_DROP_FORWARD:
        if (r->p.drop_m-c->forward>0.002f) {
            r->body_vx=travel_speed_limit(r->p.drop_m-c->forward,r->p.drop_mps);r->body_omega=correction;
        } else if (settled(c,r,dt_ms)) {
            enter(c,C_DROP_RIGHT_IN,in->now_ms);
            run_tt(out,RIGHT_GATE,1);
            return false;
        }
        return true;
    case C_DROP_RIGHT_IN:
        if (age>=DROP_RIGHT_IN_MS) {
            enter(c,C_DROP_OPEN,in->now_ms);
            out->open_gates=BOTH_GATES;
        } else run_tt(out,RIGHT_GATE,1);
        break;
    case C_DROP_OPEN:
        out->open_gates=BOTH_GATES;
        if (age>=BOTH_OPEN_MS) {
            enter(c,C_DROP_RIGHT_OUT,in->now_ms);
            run_tt(out,RIGHT_GATE,-1);
        }
        break;
    case C_DROP_RIGHT_OUT:
        out->open_gates=BOTH_GATES;
        if (age>=DROP_RIGHT_OUT_MS) enter(c,C_DROP_OUT_SETTLE,in->now_ms);
        else run_tt(out,RIGHT_GATE,-1);
        break;
    case C_DROP_OUT_SETTLE:
        out->open_gates=BOTH_GATES;
        if (age>=DROP_OUT_SETTLE_MS) {
            c->left=0;
            enter(c,C_DROP_LEFT,in->now_ms);
        }
        break;
    case C_DROP_LEFT:
        out->open_gates=BOTH_GATES;
        if (r->p.clear_left_m-c->left>0.002f) {
            r->body_vy=travel_speed_limit(r->p.clear_left_m-c->left,r->p.drop_mps);r->body_omega=correction;
        } else if (settled(c,r,dt_ms)) {
            c->forward=0;
            enter(c,C_EXIT_FORWARD,in->now_ms);
        }
        return true;
    case C_DROP_CLOSE: /* Reserved phase number; continue with doors open. */
        out->open_gates=BOTH_GATES;
        c->forward=0;
        enter(c,C_EXIT_FORWARD,in->now_ms);
        break;
    case C_EXIT_FORWARD: {
        /* Leave both doors open throughout the encoder-guided departure.
           Timed servos receive no further pulses after the unloading opening. */
        out->open_gates=BOTH_GATES;
        float remaining=r->p.exit_m-c->forward;
        if (remaining>0.002f) {
            r->body_vx=fminf(r->p.exit_mps,sqrtf(2.0f*r->p.exit_brake_mps2*fmaxf(remaining,0)));
            r->body_omega=correction;
        } else if (settled(c,r,dt_ms)) r->state=DONE;
        return true;
    }
    case C_JOG: {
        uint32_t open_ms=gate_ms(c->side,false);
        uint32_t close_at=open_ms+c->jog_ms;
        if(age<close_at) {
            out->open_gates=c->side;
            if(age>=open_ms) run_tt(out,c->side,c->jog_direction);
        } else if(age>=close_at+gate_ms(c->side,true)) robot_stop(r);
        break;
    }
    }
    return false;
}
bool cargo_step(Robot *r,const RobotInput *in,RobotOutput *out,
                float vx,float vy,float omega,uint32_t dt_ms) {
    bool wheels=advance_phase(r,in,out,vx,vy,omega,dt_ms);
    out->left_us=out->right_us=0;
    if(r->state!=CARGO_ACTIVE) return wheels;
    /* Use the new phase on the transition tick, including t=0. */
    const Cargo *c=&r->cargo;
    uint32_t age=in->now_ms-c->since;
    switch(c->phase) {
    case C_OPEN: drive_gates(out,c->side,false,age);break;
    case C_EXTEND:
        if(age>=PICKUP_CLOSE_AFTER_OUT_MS)
            drive_gates(out,c->side,true,age-PICKUP_CLOSE_AFTER_OUT_MS);
        break;
    case C_DROP_OPEN: drive_gates(out,BOTH_GATES,false,age);break;
    case C_DROP_CLOSE: break; /* No unloading close command. */
    case C_JOG: {
        uint32_t close_at=gate_ms(c->side,false)+c->jog_ms;
        if(age<close_at) drive_gates(out,c->side,false,age);
        else drive_gates(out,c->side,true,age-close_at);
        break;
    }
    default: break;
    }
    return wheels;
}
const char *cargo_phase_name(CargoPhase phase) {
    static const char *names[]={"TURN","SEEK","SETTLE","TRIM","OPEN","PUSH","REV_WAIT","EXTEND",
        "CLOSE","RETURN","LINE","DROP_FORWARD","DROP_OPEN","DROP_LEFT","DROP_CLOSE","JOG","PREP_WAIT","PREP_EXTEND","CAPTURE_CLOSE","EXIT_FORWARD","DROP_RIGHT_OUT",
        "FIFTH_SETTLE","FIFTH_LEFT_OUT","FIFTH_LEFT_IN","FIFTH_REVERSE_WAIT",
        "FIFTH_OUT_SETTLE","DROP_RIGHT_IN","DROP_OUT_SETTLE"};
    return (unsigned)phase<sizeof(names)/sizeof(names[0]) ? names[phase] : "?";
}

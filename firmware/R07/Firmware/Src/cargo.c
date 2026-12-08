#include "robot.h"
#include <math.h>
#include <string.h>
_Static_assert(PUSH_DUTY_PERCENT>0 && PUSH_DUTY_PERCENT<=100,"TT PWM range");
_Static_assert((LEFT_PUSH_POLARITY==1 || LEFT_PUSH_POLARITY==-1) &&
               (RIGHT_PUSH_POLARITY==1 || RIGHT_PUSH_POLARITY==-1),"TT polarity");
_Static_assert(LEFT_OPEN_US>=500 && LEFT_OPEN_US<=2500 && LEFT_CLOSED_US>=500 && LEFT_CLOSED_US<=2500 &&
               RIGHT_OPEN_US>=500 && RIGHT_OPEN_US<=2500 && RIGHT_CLOSED_US>=500 && RIGHT_CLOSED_US<=2500,
               "Servo pulse outside permitted range");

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
    c->heading = fifth ? r->yaw_rad + FIFTH_TURN_RAD : r->heading_ref;
    enter(c, fifth ? C_TURN : C_SEEK, in->now_ms);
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
static float travel_speed(float remaining) {
    return fminf(CARGO_TRAVEL_MPS, sqrtf(0.20f * fmaxf(remaining,0)));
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
bool cargo_step(Robot *r, const RobotInput *in, RobotOutput *out,
                float vx, float vy, float omega, uint32_t dt_ms) {
    Cargo *c=&r->cargo;
    uint32_t age=in->now_ms-c->since;
    float dt=0.001f*(float)dt_ms;
    float angle_error=c->heading-r->yaw_rad;
    float correction=clampf(2.0f*angle_error-0.12f*omega,-0.35f,0.35f);
    r->body_vx=r->body_vy=r->body_omega=0;
    if (age > CARGO_MOTION_LIMIT_MS) {robot_fault(r,F_CARGO_TIMEOUT);return false;}
    if (c->phase != C_TURN) {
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
    case C_TURN:
        if (fabsf(angle_error) > 0.025f) {
            r->body_omega=copysignf(clampf(1.6f*fabsf(angle_error),0.12f,0.5f),angle_error);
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
        if (age>=DOOR_WAIT_MS) {
            r->cargo_ready=false;
            enter(c,C_PUSH,in->now_ms);
            run_tt(out,c->side,1);
        }
        break;
    case C_PUSH: case C_EXTEND: {
        bool reverse=c->phase==C_EXTEND;
        unsigned index=c->side==LEFT_GATE ? 0u : 1u;
        uint32_t duration=reverse ? r->p.tt_extend_ms[index] : r->p.tt_push_ms[index];
        if (duration==0 || duration>CARGO_TT_LIMIT_MS) {robot_fault(r,F_BAD_PARAM);return false;}
        out->open_gates=reverse ? 0 : c->side;
        if (age>=duration) {
            if (reverse) r->cargo_ready=true;
            enter(c,reverse ? C_CLOSE : C_CAPTURE_CLOSE,in->now_ms);
        }
        else run_tt(out,c->side,reverse ? -1 : 1);
        break;
    }
    case C_CAPTURE_CLOSE:
        if (age>=DOOR_WAIT_MS) enter(c,C_REVERSE_WAIT,in->now_ms);
        break;
    case C_REVERSE_WAIT:
        if (age>=100u) {
            enter(c,C_EXTEND,in->now_ms);
            run_tt(out,c->side,-1);
        }
        break;
    case C_CLOSE:
        if (age>=DOOR_WAIT_MS) {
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
            r->body_vx=travel_speed(r->p.drop_m-c->forward);r->body_omega=correction;
        } else if (settled(c,r,dt_ms)) enter(c,C_DROP_OPEN,in->now_ms);
        return true;
    case C_DROP_OPEN:
        out->open_gates=BOTH_GATES;
        if (age>=DOOR_WAIT_MS) {c->left=0;enter(c,C_DROP_LEFT,in->now_ms);}
        break;
    case C_DROP_LEFT:
        out->open_gates=BOTH_GATES;
        if (r->p.clear_left_m-c->left>0.002f) {
            r->body_vy=travel_speed(r->p.clear_left_m-c->left);r->body_omega=correction;
        } else if (settled(c,r,dt_ms)) enter(c,C_DROP_CLOSE,in->now_ms);
        return true;
    case C_DROP_CLOSE:
        if (age>=DOOR_WAIT_MS) r->state=DONE;
        break;
    case C_JOG:
        /* Open the working gate before any short TT calibration pulse. */
        out->open_gates=c->side;
        if (age>=DOOR_WAIT_MS+c->jog_ms) {out->open_gates=0;robot_stop(r);}
        else if (age>=DOOR_WAIT_MS) run_tt(out,c->side,c->jog_direction);
        break;
    }
    return false;
}
const char *cargo_phase_name(CargoPhase phase) {
    static const char *names[]={"TURN","SEEK","SETTLE","TRIM","OPEN","PUSH","REV_WAIT","EXTEND",
        "CLOSE","RETURN","LINE","DROP_FORWARD","DROP_OPEN","DROP_LEFT","DROP_CLOSE","JOG","PREP_WAIT","PREP_EXTEND","CAPTURE_CLOSE"};
    return (unsigned)phase<sizeof(names)/sizeof(names[0]) ? names[phase] : "?";
}

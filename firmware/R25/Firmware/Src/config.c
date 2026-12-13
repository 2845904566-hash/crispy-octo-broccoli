#include "robot.h"
#include "calibration.h"
#include <math.h>
#include <string.h>
void params_defaults(Params *p) {
    const float counts[4]=CAL_CPR;
    const int8_t enc[4]=CAL_ENCODER_SIGN, mot[4]=CAL_MOTOR_SIGN;
    memset(p,0,sizeof(*p));
    p->wheel_diameter_m=0.068f;
    p->wheelbase_m=0.210f;
    p->track_m=0.330f;                  /* layout estimate; MEASURE wheel centre spacing */
    p->sensor_pitch_m=0.011f;           /* starting estimate; measure probe pitch */
    for(unsigned i=0;i<4;i++) {p->cpr[i]=counts[i];p->encoder_sign[i]=enc[i];p->motor_sign[i]=mot[i];}
    p->cruise_mps=0.08f;p->curve_mps=0.055f;p->wheel_limit_mps=0.25f;p->accel_mps2=0.35f;
    p->speed_kp=1.8f;p->speed_ki=4.0f;p->speed_ff=0.8f;p->duty_deadzone=0.08f;p->duty_limit=0.45f;
    p->steer_kp=30.0f;p->steer_kd=0.35f;
    p->lateral_kp=5.0f;p->lateral_kd=0.04f;p->yaw_kp=2.0f;p->omega_limit=1.2f;
    p->lost_search_ms=500;p->wide_timeout_ms=1000;p->run_timeout_ms=75000;
    p->gray_black_level=CAL_GRAY_BLACK_LEVEL;p->gray_reverse=CAL_GRAY_REVERSE;
    p->wide_count=6;p->marker_min_black=8;p->marker_confirm_frames=3;
    /* Mecanum lateral tracking preserves initial heading on this winding field.
       Heading hold is wheel-odometry based; no unlisted gyro is assumed. */
    p->track_mode=MODE_LATERAL;
    p->calibrated=CALIBRATION_VALID!=0;p->stop_at_markers=false;
    p->finish_after_markers=5;p->finish_offset_m=0.03f;
    p->pickup_m=PICKUP_OFFSET_M;
    p->left_trim_m=LEFT_IR_TRIM_M;
    p->right_trim_m=RIGHT_IR_TRIM_M;
    p->drop_m=DROP_FORWARD_M;
    p->clear_left_m=DROP_CLEAR_LEFT_M;
    p->fifth_seek_m=FIFTH_SEEK_MAX_M;
    p->first4_extra_m=FIRST4_EXTRA_M;
    p->fifth_advance_m=FIFTH_ADVANCE_M;
    p->fifth_turn_scale=FIFTH_TURN_SCALE;
    p->fifth_turn_max_rps=FIFTH_TURN_MAX_RPS;
    p->drop_mps=DROP_TRAVEL_MPS;
    p->exit_m=EXIT_FORWARD_M;
    p->exit_mps=EXIT_TRAVEL_MPS;
    p->exit_brake_mps2=EXIT_BRAKE_MPS2;
    for(unsigned i=0;i<STATIONS;i++) p->station_follow_ms[i]=(i<4 ? FIRST4_FOLLOW_MS : FIFTH_FOLLOW_MS);
    for(unsigned i=0;i<2;i++) {
        p->tt_initial_ms[i]=TT_INITIAL_MS;
        p->tt_push_ms[i]=TT_PUSH_MS;
        p->tt_extend_ms[i]=TT_EXTEND_MS;
    }
    p->tt_initial_ms[1]=RIGHT_TT_INITIAL_MS;
    p->tt_push_ms[1]=RIGHT_TT_PUSH_MS;
    p->tt_extend_ms[1]=RIGHT_TT_EXTEND_MS;
    CAL_APPLY(p);
}
static bool range(float x,float lo,float hi){return isfinite(x)&&x>=lo&&x<=hi;}
bool params_valid(const Params *p,bool ready) {
    if(!range(p->wheel_diameter_m,0.02f,0.3f)||!range(p->wheelbase_m,0.05f,0.5f)||
       !range(p->track_m,0.05f,0.5f)||!range(p->sensor_pitch_m,0.002f,0.03f))return false;
    for(unsigned i=0;i<4;i++) {
        if(!range(p->cpr[i],ready?20.0f:0.0f,1000000.0f))return false;
        if((p->encoder_sign[i]!=1&&p->encoder_sign[i]!=-1)||
           (p->motor_sign[i]!=1&&p->motor_sign[i]!=-1))return false;
    }
    if(!range(p->cruise_mps,0.02f,0.20f)||!range(p->curve_mps,0.02f,p->cruise_mps)||
       !range(p->wheel_limit_mps,0.05f,0.5f)||!range(p->accel_mps2,0.05f,1.0f)||
       !range(p->duty_limit,0.10f,0.70f)||!range(p->duty_deadzone,0.0f,0.25f)||
       p->duty_deadzone>=p->duty_limit||!range(p->speed_kp,0,20)||!range(p->speed_ki,0,80)||
       !range(p->speed_ff,0,10)||!range(p->steer_kp,0,100)||!range(p->steer_kd,0,5)||
       !range(p->lateral_kp,0,15)||!range(p->lateral_kd,0,1)||!range(p->yaw_kp,0,10)||
       !range(p->forward_yaw_trim,-0.05f,0.05f)||!range(p->yaw_kd,0,2)||!range(p->omega_limit,0.1f,2.0f))return false;
    if(p->marker_min_black<7||p->marker_min_black>8||p->wide_count<5||p->wide_count>8||p->marker_confirm_frames<2||p->marker_confirm_frames>10||
       p->gray_black_level>1||p->gray_reverse>1||p->track_mode>MODE_LATERAL||
       p->lost_search_ms<50||p->lost_search_ms>1000||p->wide_timeout_ms<100||
       p->wide_timeout_ms>2000||p->run_timeout_ms<1000||p->run_timeout_ms>300000)return false;
    for(unsigned i=0;i<STATIONS;i++)if(!range(p->station_offset_m[i],0,0.5f))return false;
    for(unsigned i=0;i<STATIONS;i++) if(p->station_follow_ms[i]>10000u)return false;
    for(unsigned i=0;i<2;i++) {
        if(p->tt_initial_ms[i]<50u || p->tt_initial_ms[i]>CARGO_TT_LIMIT_MS ||
           p->tt_push_ms[i]<50u || p->tt_push_ms[i]>CARGO_TT_LIMIT_MS ||
           p->tt_extend_ms[i]<50u || p->tt_extend_ms[i]>CARGO_TT_LIMIT_MS)return false;
    }
    if(p->finish_after_markers>20||p->finish_black_ms>60000u||p->station_pause_ms>60000u||!range(p->finish_offset_m,0,0.10f))return false;
    if(!range(p->pickup_m,0.0f,0.28f))return false;
    if(!range(p->left_trim_m,-0.1f,0.1f))return false;
    if(!range(p->right_trim_m,-0.1f,0.1f))return false;
    if(!range(p->drop_m,0.0f,0.35f))return false;
    if(!range(p->clear_left_m,0.01f,0.35f))return false;
    if(!range(p->fifth_seek_m,0.01f,0.25f))return false;
    if(!range(p->first4_extra_m,0.0f,0.05f))return false;
    if(!range(p->fifth_advance_m,0.0f,0.10f))return false;
    if(!range(p->fifth_turn_scale,0.25f,1.5f))return false;
    if(!range(p->fifth_turn_max_rps,0.15f,0.7f))return false;
    if(!range(p->drop_mps,0.02f,0.15f) || p->drop_mps>p->wheel_limit_mps)return false;
    if(!range(p->exit_m,0.01f,0.60f))return false;
    if(!range(p->exit_mps,0.02f,0.25f) || p->exit_mps>p->wheel_limit_mps)return false;
    if(!range(p->exit_brake_mps2,0.05f,0.50f) || p->exit_brake_mps2>p->accel_mps2)return false;
    return !ready||p->calibrated;
}

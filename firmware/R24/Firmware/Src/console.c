#include "board.h"
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef struct {const char *name;size_t offset;char type;} Setting;
static const Setting settings[]={
    {"exit_m",offsetof(Params,exit_m),'f'},
    {"exit_mps",offsetof(Params,exit_mps),'f'},
    {"exit_brake_mps2",offsetof(Params,exit_brake_mps2),'f'},

    {"first4_extra_m",offsetof(Params,first4_extra_m),'f'},
    {"fifth_advance_m",offsetof(Params,fifth_advance_m),'f'},
    {"fifth_turn_scale",offsetof(Params,fifth_turn_scale),'f'},
    {"fifth_turn_max_rps",offsetof(Params,fifth_turn_max_rps),'f'},
    {"drop_mps",offsetof(Params,drop_mps),'f'},

    {"station_follow_ms_1",offsetof(Params,station_follow_ms[0]),'u'},
    {"station_follow_ms_2",offsetof(Params,station_follow_ms[1]),'u'},
    {"station_follow_ms_3",offsetof(Params,station_follow_ms[2]),'u'},
    {"station_follow_ms_4",offsetof(Params,station_follow_ms[3]),'u'},
    {"station_follow_ms_5",offsetof(Params,station_follow_ms[4]),'u'},
    {"tt_initial_ms_left",offsetof(Params,tt_initial_ms[0]),'u'},
    {"tt_initial_ms_right",offsetof(Params,tt_initial_ms[1]),'u'},
    {"tt_push_ms_left",offsetof(Params,tt_push_ms[0]),'u'},
    {"tt_push_ms_right",offsetof(Params,tt_push_ms[1]),'u'},
    {"tt_extend_ms_left",offsetof(Params,tt_extend_ms[0]),'u'},
    {"tt_extend_ms_right",offsetof(Params,tt_extend_ms[1]),'u'},

    {"pickup_m",offsetof(Params,pickup_m),'f'},
    {"left_trim_m",offsetof(Params,left_trim_m),'f'},
    {"right_trim_m",offsetof(Params,right_trim_m),'f'},
    {"drop_m",offsetof(Params,drop_m),'f'},
    {"clear_left_m",offsetof(Params,clear_left_m),'f'},
    {"fifth_seek_m",offsetof(Params,fifth_seek_m),'f'},
    {"finish_after_markers",offsetof(Params,finish_after_markers),'b'},
    {"finish_offset_m",offsetof(Params,finish_offset_m),'f'},
    {"wheel_diameter_m",offsetof(Params,wheel_diameter_m),'f'},
    {"wheelbase_m",offsetof(Params,wheelbase_m),'f'},
    {"track_m",offsetof(Params,track_m),'f'},
    {"sensor_pitch_m",offsetof(Params,sensor_pitch_m),'f'},
    {"cruise_mps",offsetof(Params,cruise_mps),'f'},
    {"curve_mps",offsetof(Params,curve_mps),'f'},
    {"wheel_limit_mps",offsetof(Params,wheel_limit_mps),'f'},
    {"accel_mps2",offsetof(Params,accel_mps2),'f'},
    {"speed_kp",offsetof(Params,speed_kp),'f'},
    {"speed_ki",offsetof(Params,speed_ki),'f'},
    {"speed_ff",offsetof(Params,speed_ff),'f'},
    {"duty_deadzone",offsetof(Params,duty_deadzone),'f'},
    {"duty_limit",offsetof(Params,duty_limit),'f'},
    {"steer_kp",offsetof(Params,steer_kp),'f'},
    {"steer_kd",offsetof(Params,steer_kd),'f'},
    {"lateral_kp",offsetof(Params,lateral_kp),'f'},
    {"lateral_kd",offsetof(Params,lateral_kd),'f'},
    {"yaw_kp",offsetof(Params,yaw_kp),'f'},
    {"forward_yaw_trim",offsetof(Params,forward_yaw_trim),'f'},
    {"yaw_kd",offsetof(Params,yaw_kd),'f'},
    {"omega_limit",offsetof(Params,omega_limit),'f'},
    {"cpr_fl",offsetof(Params,cpr[0]),'f'},
    {"enc_fl",offsetof(Params,encoder_sign[0]),'s'},
    {"motor_fl",offsetof(Params,motor_sign[0]),'s'},
    {"cpr_fr",offsetof(Params,cpr[1]),'f'},
    {"enc_fr",offsetof(Params,encoder_sign[1]),'s'},
    {"motor_fr",offsetof(Params,motor_sign[1]),'s'},
    {"cpr_rl",offsetof(Params,cpr[2]),'f'},
    {"enc_rl",offsetof(Params,encoder_sign[2]),'s'},
    {"motor_rl",offsetof(Params,motor_sign[2]),'s'},
    {"cpr_rr",offsetof(Params,cpr[3]),'f'},
    {"enc_rr",offsetof(Params,encoder_sign[3]),'s'},
    {"motor_rr",offsetof(Params,motor_sign[3]),'s'},
    {"lost_search_ms",offsetof(Params,lost_search_ms),'u'},
    {"wide_timeout_ms",offsetof(Params,wide_timeout_ms),'u'},
    {"run_timeout_ms",offsetof(Params,run_timeout_ms),'u'},
    {"gray_black_level",offsetof(Params,gray_black_level),'b'},
    {"gray_reverse",offsetof(Params,gray_reverse),'b'},
    {"wide_count",offsetof(Params,wide_count),'b'},
    {"marker_min_black",offsetof(Params,marker_min_black),'b'},
    {"marker_confirm_frames",offsetof(Params,marker_confirm_frames),'b'},
    {"track_mode",offsetof(Params,track_mode),'e'},
    {"stop_at_markers",offsetof(Params,stop_at_markers),'B'},
    {"finish_black_ms",offsetof(Params,finish_black_ms),'u'},
    {"station_pause_ms",offsetof(Params,station_pause_ms),'u'},
    {"station_offset_1",offsetof(Params,station_offset_m[0]),'f'},
    {"station_offset_2",offsetof(Params,station_offset_m[1]),'f'},
    {"station_offset_3",offsetof(Params,station_offset_m[2]),'f'},
    {"station_offset_4",offsetof(Params,station_offset_m[3]),'f'},
    {"station_offset_5",offsetof(Params,station_offset_m[4]),'f'},
};
static bool logging=true;
static unsigned wheel_id(const char *name){
    if(!name)return 4;
    const char *const a[]={"FL","FR","RL","RR"};
    for(unsigned i=0;i<4;i++){if(strcmp(name,a[i])==0)return i;}
    return 4;
}
static bool number(const char *s,float *v){
    if(!s||!*s)return false;
    char *end;*v=strtof(s,&end);return *end=='\0'&&isfinite(*v);
}
static float setting_get(const Params *p,const Setting *s){
    const void *v=(const char *)p+s->offset;
    switch(s->type){case 'f':return *(const float *)v;case 's':return *(const int8_t *)v;
    case 'u':return (float)*(const uint32_t *)v;case 'b':return *(const uint8_t *)v;
    case 'B':return *(const bool *)v?1:0;case 'e':return (float)*(const TrackMode *)v;default:return 0;}
}
static bool setting_set(Params *p,const Setting *s,float v){
    if(s->type!='f'&&floorf(v)!=v)return false;
    void *dst=(char *)p+s->offset;
    switch(s->type){case 'f':*(float *)dst=v;break;
    case 's':if(v< -1||v>1)return false;*(int8_t *)dst=(int8_t)v;break;
    case 'u':if(v<0||v>300000)return false;*(uint32_t *)dst=(uint32_t)v;break;
    case 'b':if(v<0||v>255)return false;*(uint8_t *)dst=(uint8_t)v;break;
    case 'B':if(v!=0&&v!=1)return false;*(bool *)dst=v!=0;break;
    case 'e':if(v<0||v>1)return false;*(TrackMode *)dst=(TrackMode)(int)v;break;
    default:return false;}
    return params_valid(p,false);
}
static void show_config(const Robot *r){
    for(unsigned i=0;i<sizeof(settings)/sizeof(settings[0]);i++)
        board_log("CFG %s %.6f\r\n",settings[i].name,(double)setting_get(&r->p,&settings[i]));
    board_log("CFG calibrated %u\r\nENDCFG\r\n",r->p.calibrated?1:0);
}
void console_init(Robot *r){
    board_log("\r\nH743 D24A + TT cargo R24 / 2026-12-13\r\nHSI=64MHz PWM=20kHz CONTROL=100Hz GRAY=125Hz\r\n");
    board_log("BOOT calibrated=%u; power-on auto-start %s.\r\n",r->p.calibrated?1:0,
              r->power_on_waiting?"armed (3000 ms, confirmed narrow line anywhere)":"disarmed");
}
static void command(Robot *r,const RobotInput *in,char *line){
    char *args[7];unsigned n=0;char *token=strtok(line," \t\r");
    while(token&&n<7){args[n++]=token;token=strtok(NULL," \t\r");}
    if(n==0)return;
    if(token){board_log("ERR too many arguments\r\n");return;}
    if(n==1&&(!strcmp(args[0],"stop")||!strcmp(args[0],"reset"))){
        board_emergency_off();robot_stop(r);board_log("OK stopped\r\n");return;
    }
    if(n==1&&!strcmp(args[0],"help")){
        board_log("help | status | prepare | cargo | jog L|R in|back|gate MS | config | zero | ready | run | stop | resume\r\n");
        board_log("set NAME VALUE (IDLE only); test FL|FR|RL|RR DUTY MS (max 0.25,2000ms)\r\n");
        board_log("drive VX VY OMEGA MS (max 3000ms, calibrated); telemetry 0|1\r\n");return;
    }
    if(n==1&&!strcmp(args[0],"status")){
        board_log("STATUS %s fault=%s mask=%02X ready=%u counts=%ld,%ld,%ld,%ld\r\n",
            state_name(r->state),fault_name(r->fault),in->black_mask,r->p.calibrated?1:0,
            (long)board_counts(0),(long)board_counts(1),(long)board_counts(2),(long)board_counts(3));return;
    }
    if(n==1&&!strcmp(args[0],"prepare")){
        board_log(!in->estop && cargo_prepare(r,in->now_ms,false) ?
            "OK expanding rods\r\n" : "ERR prepare requires stopped IDLE\r\n");
        return;
    }
    if(n==1&&!strcmp(args[0],"cargo")){
        board_log("CARGO phase=%s ready=%u side=%u irL=%u irR=%u forward_mm=%ld left_mm=%ld marker=%u\r\n",
            r->state==CARGO_ACTIVE?cargo_phase_name(r->cargo.phase):state_name(r->state),
            r->cargo_ready?1u:0u,r->cargo.side,(in->ir_mask&LEFT_GATE)!=0,(in->ir_mask&RIGHT_GATE)!=0,
            (long)(r->cargo.forward*1000),(long)(r->cargo.left*1000),r->marker_count);
        return;
    }
    if(n==4&&!strcmp(args[0],"jog")){
        unsigned side=!strcmp(args[1],"L")?LEFT_GATE:(!strcmp(args[1],"R")?RIGHT_GATE:0);
        int direction=!strcmp(args[2],"in")?1:(!strcmp(args[2],"back")?-1:(!strcmp(args[2],"gate")?0:2));
        float ms=0;
        bool ok=!in->estop && number(args[3],&ms) && ms>=50 && ms<=500 && floorf(ms)==ms &&
                cargo_jog(r,(uint8_t)side,direction,(uint32_t)ms,in->now_ms);
        board_log(ok?"OK jog\r\n":"ERR jog: stop first; L|R in|back|gate 50..500 ms\r\n");
        return;
    }
    if(n==1&&!strcmp(args[0],"config")){show_config(r);return;}
    if(n==2&&!strcmp(args[0],"telemetry")&&(!strcmp(args[1],"0")||!strcmp(args[1],"1"))){
        logging=args[1][0]=='1';board_log("OK telemetry %u\r\n",logging?1:0);return;
    }
    if(n==1&&!strcmp(args[0],"zero")&&r->state==IDLE){board_zero_counts();board_log("OK counters zero\r\n");return;}
    if(n==1&&!strcmp(args[0],"ready")&&r->state==IDLE){
        Params p=r->p;p.calibrated=true;
        if(params_valid(&p,true)){r->p=p;board_log("OK calibrated (RAM only; save profile for reuse)\r\n");}
        else board_log("ERR set all four wheel CPR first, verify signs and parameters\r\n");
        return;
    }
    if(n==1&&!strcmp(args[0],"run")){
        board_log(robot_start(r,in)?"OK following\r\n":"ERR need IDLE, calibrated CPR, visible normal line, no estop\r\n");return;
    }
    if(n==1&&!strcmp(args[0],"resume")){
        board_log(robot_resume(r,in->now_ms)?"OK resumed\r\n":"ERR not AT_STATION\r\n");return;
    }
    if(n==3&&!strcmp(args[0],"set")&&r->state==IDLE){
        float v;
        if(number(args[2],&v))for(unsigned i=0;i<sizeof(settings)/sizeof(settings[0]);i++){
            if(!strcmp(args[1],settings[i].name)){
                Params p=r->p;
                if(setting_set(&p,&settings[i],v)){r->p=p;board_log("OK set %s %.6f\r\n",args[1],(double)v);}
                else board_log("ERR parameter range or dependency\r\n");
                return;
            }
        }
        board_log("ERR unknown parameter or invalid number\r\n");return;
    }
    if(n==4&&!strcmp(args[0],"test")){
        float d,ms;
        bool ok=number(args[2],&d)&&number(args[3],&ms)&&ms>=50&&ms<=2000&&floorf(ms)==ms&&!in->estop;
        if(ok)ok=robot_test(r,wheel_id(args[1]),d,(uint32_t)ms,in->now_ms);
        board_log(ok?"OK wheel test\r\n":"ERR test: IDLE, wheel FL/FR/RL/RR, duty <=0.25,50..2000ms\r\n");return;
    }
    if(n==5&&!strcmp(args[0],"drive")){
        float x,y,w,ms;
        bool ok=number(args[1],&x)&&number(args[2],&y)&&number(args[3],&w)&&number(args[4],&ms)&&
                ms>=50&&ms<=3000&&floorf(ms)==ms&&!in->estop;
        if(ok)ok=robot_drive(r,x,y,w,(uint32_t)ms,in->now_ms);
        board_log(ok?"OK timed drive\r\n":"ERR drive: calibrated IDLE, limited velocity,50..3000ms\r\n");return;
    }
    board_log("ERR command/state; type help\r\n");
}
void console_poll(Robot *r,const RobotInput *in){
    static char line[128];static unsigned length;static bool discard;
    if(board_serial_overrun()){length=0;discard=true;board_emergency_off();robot_stop(r);board_log("ERR serial overrun; stopped\r\n");}
    for(unsigned count=0;count<32;count++){
        int ch=board_serial_get();if(ch<0)break;
        if(ch=='\n'){
            if(!discard){line[length]='\0';command(r,in,line);}
            length=0;discard=false;
        }else if(ch=='\r'){}else if(ch>=32&&ch<=126){
            if(length+1>=sizeof(line)){discard=true;length=0;board_log("ERR line too long\r\n");}
            else if(!discard)line[length++]=(char)ch;
        }else{discard=true;length=0;}
    }
}
void console_telemetry(const Robot *r,const RobotInput *in,const RobotOutput *out){
    if(!logging)return;
    board_log("T,%lu,%s,%s,%02X,%.4f,%.4f,%.4f,%u,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%ld,%ld,%ld,%ld\r\n",
        (unsigned long)in->now_ms,state_name(r->state),fault_name(r->fault),in->black_mask,
        (double)r->error_filtered,(double)r->distance_m,(double)r->yaw_rad,r->marker_count,
        (double)r->measured[0],(double)r->measured[1],(double)r->measured[2],(double)r->measured[3],
        (double)out->duty[0],(double)out->duty[1],(double)out->duty[2],(double)out->duty[3],
        (long)board_counts(0),(long)board_counts(1),(long)board_counts(2),(long)board_counts(3));
}

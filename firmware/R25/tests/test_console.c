#include "board.h"
#include <assert.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
static char logs[16384];static size_t log_size;
static const char *receive="";static bool overflow,off;static int32_t raw_counts[4];
void board_emergency_off(void){off=true;}
int32_t board_counts(unsigned i){return raw_counts[i];}
void board_zero_counts(void){memset(raw_counts,0,sizeof(raw_counts));}
int board_serial_get(void){return *receive?(unsigned char)*receive++:-1;}
bool board_serial_overrun(void){bool value=overflow;overflow=false;return value;}
void board_log(const char *fmt,...){
    va_list ap;va_start(ap,fmt);int n=vsnprintf(logs+log_size,sizeof(logs)-log_size,fmt,ap);va_end(ap);
    if(n>0&&log_size+(size_t)n<sizeof(logs))log_size+=(size_t)n;
}
static void send(Robot *r,RobotInput *in,const char *text){
    log_size=0;logs[0]=0;receive=text;for(unsigned i=0;i<20;i++)console_poll(r,in);
}
int main(int argc,char **argv){
    Robot r;RobotInput in={0};Params p;params_defaults(&p);robot_init(&r,&p,0);
    in.black_mask=0x18;in.gray_frame=1;
    if(argc>1&&!strcmp(argv[1],"--dump")){send(&r,&in,"config\n");printf("%s",logs);return 0;}
    send(&r,&in,"set first4_extra_m 0\n");assert(r.p.first4_extra_m==0);
    send(&r,&in,"set first4_extra_m 0.051\n");assert(r.p.first4_extra_m==0);
    send(&r,&in,"set first4_extra_m -0.01\n");assert(r.p.first4_extra_m==0);
    send(&r,&in,"set first4_extra_m 0.010\n");assert(r.p.first4_extra_m==0.010f);
    send(&r,&in,"set fifth_advance_m 0\n");assert(r.p.fifth_advance_m==0);
    send(&r,&in,"set fifth_advance_m -0.01\n");assert(r.p.fifth_advance_m==0);
    send(&r,&in,"set fifth_advance_m 0.11\n");assert(r.p.fifth_advance_m==0);
    send(&r,&in,"set fifth_advance_m 0.030\n");assert(r.p.fifth_advance_m==0.030f);
    send(&r,&in,"set exit_mps 0.30\n");assert(r.p.exit_mps==0.25f);
    send(&r,&in,"set exit_brake_mps2 0.60\n");assert(r.p.exit_brake_mps2==0.25f);
    send(&r,&in,"set exit_m -0.30\n");assert(r.p.exit_m==0.30f);
    send(&r,&in,"set fifth_turn_scale 0\n");assert(r.p.fifth_turn_scale>0.69f);
    send(&r,&in,"set fifth_turn_max_rps 2\n");assert(r.p.fifth_turn_max_rps==0.35f);
    send(&r,&in,"set drop_mps 0.30\n");assert(r.p.drop_mps==0.10f);
    send(&r,&in,"set station_follow_ms_1 2300\n");assert(r.p.station_follow_ms[0]==2300u);
    send(&r,&in,"set station_follow_ms_1 10001\n");assert(r.p.station_follow_ms[0]==2300u);
    send(&r,&in,"set station_follow_ms_2 0\n");assert(r.p.station_follow_ms[1]==0u);
    send(&r,&in,"set tt_push_ms_left 1700\n");assert(r.p.tt_push_ms[0]==1700u);
    send(&r,&in,"set tt_push_ms_left 6001\n");assert(r.p.tt_push_ms[0]==1700u);
    send(&r,&in,"set tt_initial_ms_right 0\n");assert(r.p.tt_initial_ms[1]==RIGHT_TT_INITIAL_MS);
    send(&r,&in,"run\n");assert(r.state==IDLE);assert(strstr(logs,"ERR"));
    send(&r,&in,"ready\n");assert(!r.p.calibrated);
    send(&r,&in,"set cpr_fl nan\n");assert(r.p.cpr[0]==0);
    send(&r,&in,"set enc_fl 257\n");assert(r.p.encoder_sign[0]==1);
    send(&r,&in,"set cruise_mps 9\n");assert(r.p.cruise_mps==0.08f);
    send(&r,&in,"set stop_at_markers 2\n");assert(!r.p.stop_at_markers);
    send(&r,&in,"set cpr_fl 1560\nset cpr_fr 1560\nset cpr_rl 1560\nset cpr_rr 1560\nready\n");
    assert(r.p.calibrated);assert(r.p.cpr[3]==1560);
    send(&r,&in,"drive 0.1 0 0 inf\n");assert(r.state==IDLE);
    send(&r,&in,"test FL 0.9 500\n");assert(r.state==IDLE);
    send(&r,&in,"test FL 0.1 500\n");assert(r.state==TEST_WHEEL);
    off=false;send(&r,&in,"stop\n");assert(r.state==IDLE&&off);
    send(&r,&in,"set track_mode 0\n");assert(r.p.track_mode==MODE_STEER);
    send(&r,&in,"run\n");assert(r.state==FOLLOW);
    send(&r,&in,"set cpr_fl 2000\n");assert(r.p.cpr[0]==1560);
    send(&r,&in,"stop\n");assert(r.state==IDLE);
    char overlong[160];memset(overlong,'a',sizeof(overlong));strcpy(overlong+145,"run\n");
    send(&r,&in,overlong);assert(r.state==IDLE);
    send(&r,&in,"run\n");assert(r.state==FOLLOW);
    overflow=true;send(&r,&in,"run\n");assert(r.state==IDLE);
    send(&r,&in,"config\n");assert(strstr(logs,"CFG calibrated 1"));assert(strstr(logs,"ENDCFG"));
    RobotOutput output={0};log_size=0;console_telemetry(&r,&in,&output);
    assert(strstr(logs,"T,0,IDLE,NONE,18,"));
    printf("PASS console parser: bounds, invalid numbers, state guards, overrun, config and telemetry\n");
    return 0;
}

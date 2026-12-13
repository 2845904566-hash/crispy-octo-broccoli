#ifndef ROBOT_H
#define ROBOT_H
#include <stdbool.h>
#include <stdint.h>
#include "cargo.h"
#define WHEELS 4
#define STATIONS 5
#define ROBOT_POWER_ON_WAIT_MS 3000u
#define ROBOT_START_LINE_FRAMES 4u
enum { FL=0, FR=1, RL=2, RR=3 };
typedef enum { MODE_STEER=0, MODE_LATERAL=1 } TrackMode;
typedef enum { IDLE, FOLLOW, SEARCH, CROSS_MARK, MANUAL, TEST_WHEEL,
               APPROACH, AT_STATION, DONE, FAULT, CARGO_ACTIVE } RobotState;
typedef enum { F_NONE, F_ESTOP, F_TIMING, F_SENSOR_STALE, F_LINE_LOST,
               F_WIDE_TIMEOUT, F_ENCODER, F_RUN_TIMEOUT, F_BAD_PARAM, F_CARGO_IR, F_CARGO_TIMEOUT } Fault;
typedef struct {
    float wheel_diameter_m, wheelbase_m, track_m, sensor_pitch_m;
    float cpr[WHEELS];                 /* x4 counts per OUTPUT/WHEEL revolution */
    int8_t encoder_sign[WHEELS], motor_sign[WHEELS];
    float cruise_mps, curve_mps, wheel_limit_mps, accel_mps2;
    float speed_kp, speed_ki, speed_ff, duty_deadzone, duty_limit;
    float steer_kp, steer_kd, lateral_kp, lateral_kd, yaw_kp, yaw_kd, omega_limit, forward_yaw_trim;
    uint32_t lost_search_ms, wide_timeout_ms, run_timeout_ms, station_pause_ms, finish_black_ms;
    uint8_t gray_black_level, gray_reverse, wide_count, marker_min_black, marker_confirm_frames;
    TrackMode track_mode;
    bool calibrated, stop_at_markers;
    uint8_t finish_after_markers;
    float pickup_m, left_trim_m, right_trim_m, drop_m, clear_left_m, fifth_seek_m;
    float first4_extra_m; /* stations 1..4 only, after timed following and before braking */
    float fifth_advance_m; /* reduce the pre-turn travel relative to timed follow */
    float fifth_turn_scale, fifth_turn_max_rps, drop_mps;
    float exit_m, exit_mps, exit_brake_mps2;
    float finish_offset_m;
    float station_offset_m[STATIONS];   /* optional odometry correction AFTER timed follow/stop */
    uint32_t station_follow_ms[STATIONS]; /* confirmed transverse bar -> follow -> brake */
    uint32_t tt_initial_ms[2], tt_push_ms[2], tt_extend_ms[2]; /* physical LEFT=0, RIGHT=1 */
} Params;
typedef struct { float integral; } PI;
typedef struct {
    uint32_t now_ms, gray_ms, gray_frame;
    uint8_t black_mask;                /* bit0 physical left ... bit7 physical right */
    int32_t encoder_delta[WHEELS];
    bool estop;
    uint8_t ir_mask; /* bit 0 left, bit 1 right; 1 = detected */
} RobotInput;
typedef struct { bool enabled; float duty[WHEELS]; uint8_t open_gates; int8_t tt_left, tt_right; uint16_t left_us, right_us; } RobotOutput;
typedef struct {
    Params p;
    RobotState state;
    bool cargo_enabled;
    bool cargo_ready; /* both rods expanded, TT motors stopped */
    uint8_t station_clear_ir;
    Cargo cargo;
    Fault fault;
    PI pi[WHEELS];
    float measured[WHEELS], target[WHEELS], previous_target[WHEELS];
    float distance_m, yaw_rad, heading_ref, error_m, error_filtered, derivative;
    float last_turn, last_lateral, last_forward, body_vx, body_vy, body_omega;
    float manual_vx, manual_vy, manual_omega, test_duty, approach_goal;
    float marker_distance, search_side;
    uint32_t started_ms, state_ms, last_step_ms, last_gray_frame, last_normal_ms, last_line_ms;
    uint32_t observed_frame, observed_ms, black_since_ms;
    bool observing_black;
    uint32_t command_deadline_ms, encoder_bad_ms[WHEELS];
    uint16_t marker_count;
    uint8_t marker_frames, clear_frames, test_index;
    bool marker_locked, have_line, line_initialized, marker_event, finishing;
    bool station_extra_active;
    float station_extra_start_m;
    bool station_pending;
    uint32_t station_deadline_ms;
    uint32_t power_on_deadline_ms;
    bool power_on_waiting;
    uint8_t power_on_valid_frames;
} Robot;
bool cargo_prepare(Robot *r,uint32_t now,bool auto_follow);
void cargo_begin(Robot *r,const RobotInput *in);
bool cargo_step(Robot *r,const RobotInput *in,RobotOutput *out,float vx,float vy,float omega,uint32_t dt_ms);
bool cargo_jog(Robot *r,uint8_t side,int direction,uint32_t ms,uint32_t now);
void params_defaults(Params *p);
bool params_valid(const Params *p, bool require_calibrated);
float clampf(float x,float lo,float hi);
int32_t encoder_delta16(uint16_t current,uint16_t previous);
float speed_pi(PI *pi, const Params *p, float target, float measured, float dt);
void mecanum_inverse(float vx,float vy,float omega,float k,float limit,float out[WHEELS]);
void mecanum_forward(const float v[WHEELS],float k,float *vx,float *vy,float *omega);
bool line_position(uint8_t mask,float pitch,float *position,unsigned *count);
void robot_observe_gray(Robot *r,const RobotInput *in);
void robot_init(Robot *r,const Params *p,uint32_t now);
void robot_arm_power_on_start(Robot *r,uint32_t now);
void robot_power_on_tick(Robot *r,const RobotInput *in);
bool robot_start(Robot *r,const RobotInput *in);
bool robot_drive(Robot *r,float vx,float vy,float omega,uint32_t duration,uint32_t now);
bool robot_test(Robot *r,unsigned wheel,float duty,uint32_t duration,uint32_t now);
void robot_stop(Robot *r);
void robot_fault(Robot *r,Fault fault);
bool robot_resume(Robot *r,uint32_t now);
void robot_step(Robot *r,const RobotInput *in,RobotOutput *out);
const char *state_name(RobotState s);
const char *fault_name(Fault f);
#endif

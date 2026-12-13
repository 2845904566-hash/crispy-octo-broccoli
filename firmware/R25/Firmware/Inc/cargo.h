#ifndef CARGO_H
#define CARGO_H
#include <stdbool.h>
#include <stdint.h>
#include "servo_limits.h"

/* Distances in the vehicle frame, starting at complete standstill. */
#define PICKUP_OFFSET_M       0.080f
#define PICKUP_WINDOW_M       0.035f
#define LEFT_IR_TRIM_M        0.000f /* signed correction from trigger-stop position */
#define RIGHT_IR_TRIM_M       0.000f
#define FIFTH_SEEK_MAX_M      0.080f
#define FIFTH_TURN_RAD       (-1.57079633f) /* clockwise; left door faces block */
#define DROP_FORWARD_M        0.250f
#define DROP_CLEAR_LEFT_M     0.200f
#define CARGO_TRAVEL_MPS      0.030f
/* R08 scale produced about 85deg: retain speed, increase scale by 90/85. */
#define FIFTH_TURN_SCALE      ((90.0f / 130.0f) * (90.0f / 85.0f))
#define FIFTH_ADVANCE_M       0.030f
#define FIFTH_TURN_MAX_RPS    0.350f
#define DROP_TRAVEL_MPS      0.100f
#define EXIT_FORWARD_M       0.300f
#define EXIT_TRAVEL_MPS      0.250f /* existing configured wheel-speed ceiling */
#define EXIT_BRAKE_MPS2      0.250f
/* Startup 1.0s, stations 1-4 use 1.0s per stroke. No position feedback. */
#define TT_INITIAL_MS         1000u
#define TT_PUSH_MS            1000u
#define TT_EXTEND_MS          1000u
#define RIGHT_TT_INITIAL_MS   1000u
#define RIGHT_TT_PUSH_MS      1000u
#define RIGHT_TT_EXTEND_MS    1000u /* provisional separate outward calibration, not position feedback */
#define FIRST4_EXTRA_M        0.010f
#define FIRST4_FOLLOW_MS      1100u
#define FIFTH_FOLLOW_MS       800u
#define PUSH_DUTY_PERCENT     100u
#define LEFT_PUSH_POLARITY    1
#define RIGHT_PUSH_POLARITY   (-1)
#define DOOR_WAIT_MS          ((BOTH_OPEN_MS>BOTH_CLOSE_MS)?BOTH_OPEN_MS:BOTH_CLOSE_MS)
#define PICKUP_REVERSE_WAIT_MS 100u
#define PICKUP_CLOSE_AFTER_OUT_MS 400u
#define PICKUP_FINAL_WAIT_MS  100u
/* Timed retraction only. There is no end switch on either rack. */
#define FIFTH_LEFT_IN_MS        800u
#define FIFTH_REVERSE_WAIT_MS   200u
#define FIFTH_LEFT_OUT_MS       2000u
#define FIFTH_OUT_SETTLE_MS     200u
#define FIFTH_PUSH_MS           2000u
#define FIFTH_EXTEND_MS         800u
#define DROP_RIGHT_IN_MS        800u
#define DROP_RIGHT_OUT_MS       3000u
#define DROP_OUT_SETTLE_MS      200u
#define CARGO_MOTION_LIMIT_MS 30000u
#define CARGO_TT_LIMIT_MS     6000u
enum { LEFT_GATE=1, RIGHT_GATE=2, BOTH_GATES=3 };
typedef enum {
    C_TURN, C_SEEK, C_SETTLE, C_TRIM, C_OPEN, C_PUSH, C_REVERSE_WAIT, C_EXTEND,
    C_CLOSE, C_RETURN, C_LINE, C_DROP_FORWARD, C_DROP_OPEN, C_DROP_LEFT,
    C_DROP_CLOSE, C_JOG, C_PREP_WAIT, C_PREP_EXTEND, C_CAPTURE_CLOSE, C_EXIT_FORWARD, C_DROP_RIGHT_OUT,
    C_FIFTH_SETTLE, C_FIFTH_LEFT_OUT,
    C_FIFTH_LEFT_IN, C_FIFTH_REVERSE_WAIT, C_FIFTH_OUT_SETTLE,
    C_DROP_RIGHT_IN, C_DROP_OUT_SETTLE
} CargoPhase;
typedef struct {
    CargoPhase phase;
    uint32_t since, ir_ms, quiet_ms, jog_ms;
    float forward, left, heading, pickup_travel;
    uint8_t side, clear_ir;
    int8_t jog_direction;
    bool preparing, auto_follow;
} Cargo;
const char *cargo_phase_name(CargoPhase phase);
#endif

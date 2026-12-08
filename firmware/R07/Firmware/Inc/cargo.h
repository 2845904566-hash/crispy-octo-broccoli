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
#define DROP_FORWARD_M        0.150f
#define DROP_CLEAR_LEFT_M     0.160f
#define CARGO_TRAVEL_MPS      0.030f
/* Timed strokes: initial outward 1.3s, then inward/outward 1.6s. No position feedback. */
#define TT_INITIAL_MS         1300u
#define TT_PUSH_MS            1600u
#define TT_EXTEND_MS          1600u
#define STATION_FOLLOW_MS     1000u
#define PUSH_DUTY_PERCENT     100u
#define LEFT_PUSH_POLARITY    1
#define RIGHT_PUSH_POLARITY   (-1)
#define LEFT_CLOSED_US        LEFT_SERVO_CLOSED_US
#define LEFT_OPEN_US          LEFT_SERVO_OPEN_US
#define RIGHT_CLOSED_US       RIGHT_SERVO_CLOSED_US
#define RIGHT_OPEN_US         RIGHT_SERVO_OPEN_US
#define DOOR_WAIT_MS          450u
#define CARGO_MOTION_LIMIT_MS 30000u
#define CARGO_TT_LIMIT_MS     6000u
enum { LEFT_GATE=1, RIGHT_GATE=2, BOTH_GATES=3 };
typedef enum {
    C_TURN, C_SEEK, C_SETTLE, C_TRIM, C_OPEN, C_PUSH, C_REVERSE_WAIT, C_EXTEND,
    C_CLOSE, C_RETURN, C_LINE, C_DROP_FORWARD, C_DROP_OPEN, C_DROP_LEFT,
    C_DROP_CLOSE, C_JOG, C_PREP_WAIT, C_PREP_EXTEND, C_CAPTURE_CLOSE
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

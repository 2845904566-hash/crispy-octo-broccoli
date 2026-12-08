#ifndef SERVO_LIMITS_H
#define SERVO_LIMITS_H
#include <stdint.h>

/* Angle commands are relative to the installed closed-door position.
   Refined from approximately 80 degrees for the previous 750us pulse change.
   The 90 degree target remains subject to physical measurement. */
#define SERVO_MAX_TRAVEL_DEG 90
#define SERVO_PULSE_PER_90_US 844
#define LEFT_SERVO_CLOSED_US 1500
#define RIGHT_SERVO_CLOSED_US 1500
#define LEFT_SERVO_OPEN_DEG 90
#define RIGHT_SERVO_OPEN_DEG (-90)
_Static_assert(SERVO_PULSE_PER_90_US>0 && SERVO_PULSE_PER_90_US<=1000,"Calibrate pulse span before increasing");
_Static_assert(LEFT_SERVO_OPEN_DEG>=-90 && LEFT_SERVO_OPEN_DEG<=90 &&
               RIGHT_SERVO_OPEN_DEG>=-90 && RIGHT_SERVO_OPEN_DEG<=90,"Door travel exceeds 90 degree command");
#define SERVO_OFFSET_US(degrees) ((degrees)*SERVO_PULSE_PER_90_US/90)
#define LEFT_SERVO_OPEN_US (LEFT_SERVO_CLOSED_US+SERVO_OFFSET_US(LEFT_SERVO_OPEN_DEG))
#define RIGHT_SERVO_OPEN_US (RIGHT_SERVO_CLOSED_US+SERVO_OFFSET_US(RIGHT_SERVO_OPEN_DEG))

static inline uint16_t servo_limited_pulse(int closed_us,int travel_degrees) {
    if(travel_degrees>SERVO_MAX_TRAVEL_DEG) travel_degrees=SERVO_MAX_TRAVEL_DEG;
    if(travel_degrees<-SERVO_MAX_TRAVEL_DEG) travel_degrees=-SERVO_MAX_TRAVEL_DEG;
    int pulse=closed_us+SERVO_OFFSET_US(travel_degrees);
    if(pulse<500) pulse=500;
    if(pulse>2500) pulse=2500;
    return (uint16_t)pulse;
}
static inline uint16_t servo_limit_pulse_us(int closed_us,int requested_us) {
    int low=closed_us-SERVO_PULSE_PER_90_US;
    int high=closed_us+SERVO_PULSE_PER_90_US;
    if(low<500) low=500;
    if(high>2500) high=2500;
    if(requested_us<low) requested_us=low;
    if(requested_us>high) requested_us=high;
    return (uint16_t)requested_us;
}
#endif

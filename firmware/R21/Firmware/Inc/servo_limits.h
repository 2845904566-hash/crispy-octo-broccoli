#ifndef SERVO_LIMITS_H
#define SERVO_LIMITS_H
#include <stdint.h>
/* R21: LEFT door PB15 (OUT3/4); RIGHT door PB14 (OUT1/2). Begin with both doors mechanically closed.
   Zero output disables PWM. No pulse is an absolute door position. */
#define LEFT_OPEN_US    1560u
#define LEFT_CLOSE_US   1440u
#define RIGHT_OPEN_US   1440u
#define RIGHT_CLOSE_US  1560u
#define LEFT_OPEN_MS    1150u
#define RIGHT_OPEN_MS   1000u
#define LEFT_CLOSE_MS   1100u
#define RIGHT_CLOSE_MS   900u
#define BOTH_OPEN_MS  ((LEFT_OPEN_MS>RIGHT_OPEN_MS)?LEFT_OPEN_MS:RIGHT_OPEN_MS)
#define BOTH_CLOSE_MS ((LEFT_CLOSE_MS>RIGHT_CLOSE_MS)?LEFT_CLOSE_MS:RIGHT_CLOSE_MS)
_Static_assert(LEFT_OPEN_US>1500 && LEFT_CLOSE_US<1500 &&
               RIGHT_OPEN_US<1500 && RIGHT_CLOSE_US>1500, "Check timed servo directions");
_Static_assert(LEFT_CLOSE_US>=1400 && RIGHT_OPEN_US>=1400 &&
               LEFT_OPEN_US<=1600 && RIGHT_CLOSE_US<=1600, "Check bench pulse range");
_Static_assert(LEFT_OPEN_MS && LEFT_CLOSE_MS && RIGHT_OPEN_MS && RIGHT_CLOSE_MS &&
               BOTH_OPEN_MS<=1500 && BOTH_CLOSE_MS<=1500, "Check maximum door run time");
#endif

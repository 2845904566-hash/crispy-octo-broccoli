#ifndef D24A_H
#define D24A_H
#include "robot.h"
#define D24A_PWM_COUNTS 3200u
#define D24A_DUTY_LIMIT 0.70f
/* Logical pin levels before the non-inverting level buffers. */
typedef struct {
    bool stby;
    uint16_t pwm[WHEELS];
    uint8_t in1[WHEELS],in2[WHEELS];
} D24APlan;
/* Disabled/invalid commands clear ALL outputs and reversal history.
 * An individual idle/reversing wheel coasts while the others can drive.
 * Returns false for invalid input; the returned plan remains disabled. */
bool d24a_plan(const RobotOutput *out,const Params *p,int8_t last[WHEELS],D24APlan *plan);
#endif

#ifndef ROD_ONCE_H
#define ROD_ONCE_H
#include "robot.h"
#include <string.h>
#define ROD_WAIT_MS 3000u
#define ROD_INITIAL_OBSERVE_MS 1500u
#define ROD_BETWEEN_MS 2000u
#define ROD_REVERSE_WAIT_MS 100u
typedef enum {RT_WAIT,RT_INITIAL,RT_INITIAL_HOLD,RT_LEFT_OPEN,RT_LEFT_PUSH,
 RT_LEFT_CLOSE,RT_LEFT_REVERSE,RT_LEFT_OUT,RT_BETWEEN,RT_RIGHT_OPEN,
 RT_RIGHT_PUSH,RT_RIGHT_CLOSE,RT_RIGHT_REVERSE,RT_RIGHT_OUT,RT_DONE} RodPhase;
typedef struct {RobotOutput out;RodPhase phase;bool finished;} RodCommand;
static inline uint32_t rod_total_ms(const Params *p) {
 uint32_t initial=p->tt_initial_ms[0]>p->tt_initial_ms[1]?p->tt_initial_ms[0]:p->tt_initial_ms[1];
 return ROD_WAIT_MS+initial+ROD_INITIAL_OBSERVE_MS+ROD_BETWEEN_MS+4u*DOOR_WAIT_MS+
        2u*ROD_REVERSE_WAIT_MS+p->tt_push_ms[0]+p->tt_extend_ms[0]+p->tt_push_ms[1]+p->tt_extend_ms[1];
}
static inline RodCommand rod_command(uint32_t ms,const Params *p) {
 RodCommand c;memset(&c,0,sizeof(c));c.phase=RT_WAIT;
 if(ms<ROD_WAIT_MS)return c;
 ms-=ROD_WAIT_MS;
 uint32_t initial=p->tt_initial_ms[0]>p->tt_initial_ms[1]?p->tt_initial_ms[0]:p->tt_initial_ms[1];
 if(ms<initial) {
  c.phase=RT_INITIAL;
  if(ms<p->tt_initial_ms[0])c.out.tt_left=-LEFT_PUSH_POLARITY;
  if(ms<p->tt_initial_ms[1])c.out.tt_right=-RIGHT_PUSH_POLARITY;
  return c;
 } ms-=initial;
 if(ms<ROD_INITIAL_OBSERVE_MS){c.phase=RT_INITIAL_HOLD;return c;}ms-=ROD_INITIAL_OBSERVE_MS;
 if(ms<DOOR_WAIT_MS){c.phase=RT_LEFT_OPEN;if(ms<LEFT_OPEN_MS)c.out.left_us=LEFT_OPEN_US;c.out.open_gates=LEFT_GATE;return c;}ms-=DOOR_WAIT_MS;
 if(ms<p->tt_push_ms[0]){c.phase=RT_LEFT_PUSH;c.out.open_gates=LEFT_GATE;c.out.tt_left=LEFT_PUSH_POLARITY;return c;}ms-=p->tt_push_ms[0];
 if(ms<DOOR_WAIT_MS){c.phase=RT_LEFT_CLOSE;if(ms<LEFT_CLOSE_MS)c.out.left_us=LEFT_CLOSE_US;return c;}ms-=DOOR_WAIT_MS;
 if(ms<ROD_REVERSE_WAIT_MS){c.phase=RT_LEFT_REVERSE;return c;}ms-=ROD_REVERSE_WAIT_MS;
 if(ms<p->tt_extend_ms[0]){c.phase=RT_LEFT_OUT;c.out.tt_left=-LEFT_PUSH_POLARITY;return c;}ms-=p->tt_extend_ms[0];
 if(ms<ROD_BETWEEN_MS){c.phase=RT_BETWEEN;return c;}ms-=ROD_BETWEEN_MS;
 if(ms<DOOR_WAIT_MS){c.phase=RT_RIGHT_OPEN;if(ms<RIGHT_OPEN_MS)c.out.right_us=RIGHT_OPEN_US;c.out.open_gates=RIGHT_GATE;return c;}ms-=DOOR_WAIT_MS;
 if(ms<p->tt_push_ms[1]){c.phase=RT_RIGHT_PUSH;c.out.open_gates=RIGHT_GATE;c.out.tt_right=RIGHT_PUSH_POLARITY;return c;}ms-=p->tt_push_ms[1];
 if(ms<DOOR_WAIT_MS){c.phase=RT_RIGHT_CLOSE;if(ms<RIGHT_CLOSE_MS)c.out.right_us=RIGHT_CLOSE_US;return c;}ms-=DOOR_WAIT_MS;
 if(ms<ROD_REVERSE_WAIT_MS){c.phase=RT_RIGHT_REVERSE;return c;}ms-=ROD_REVERSE_WAIT_MS;
 if(ms<p->tt_extend_ms[1]){c.phase=RT_RIGHT_OUT;c.out.tt_right=-RIGHT_PUSH_POLARITY;return c;}
 c.phase=RT_DONE;c.finished=true;return c;
}
#endif

#ifndef TEST_BOARD_H
#define TEST_BOARD_H
#include "robot.h"
void board_emergency_off(void);
int32_t board_counts(unsigned i);
void board_zero_counts(void);
int board_serial_get(void);
bool board_serial_overrun(void);
void board_log(const char *format,...);
void console_init(Robot *r);
void console_poll(Robot *r,const RobotInput *in);
void console_telemetry(const Robot *r,const RobotInput *in,const RobotOutput *out);
#endif

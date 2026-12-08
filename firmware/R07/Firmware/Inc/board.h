#ifndef BOARD_H
#define BOARD_H
#include "robot.h"
#include "stm32h7xx_hal.h"
void board_init(void);
void board_emergency_off(void);
void board_cargo_apply(const RobotOutput *out,RobotState state);
void board_apply(const RobotOutput *out,const Params *p);
void board_sample_encoders(int32_t delta[4]);
void board_zero_counts(void);
int32_t board_counts(unsigned i);
void board_gray_tick(uint32_t now);
void board_gray_input(RobotInput *in,const Params *p);
bool board_estop(void);
bool board_start_event(uint32_t now);
int board_serial_get(void);
bool board_serial_overrun(void);
void board_serial_pump(void);
void board_log(const char *format,...);
void board_watchdog_refresh(void);
void board_panic(void);
void console_init(Robot *r);
void console_poll(Robot *r,const RobotInput *in);
void console_telemetry(const Robot *r,const RobotInput *in,const RobotOutput *out);
#endif

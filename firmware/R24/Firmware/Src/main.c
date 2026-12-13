#include "board.h"
static Robot robot;
static RobotInput input;
static RobotOutput output;
int main(void) {
    board_init();
    Params p;
    params_defaults(&p);
    uint32_t boot_ms = HAL_GetTick();
    robot_init(&robot,&p,boot_ms);
    robot.cargo_enabled=true;
    if (params_valid(&p,true)) {
        (void)cargo_prepare(&robot,boot_ms,true);
    }
    console_init(&robot);
    uint32_t last_control=HAL_GetTick(),last_log=last_control;
    for(;;) {
        uint32_t now=HAL_GetTick();input.now_ms=now;input.estop=board_estop();
        /* Physical stop is checked on every loop, before any console work. */
        if(input.estop){board_emergency_off();robot_fault(&robot,F_ESTOP);}
        board_gray_tick(now);board_gray_input(&input,&robot.p);
        robot_observe_gray(&robot,&input);
        robot_power_on_tick(&robot,&input);
        if(board_start_event(now)){
            if(robot.state==IDLE && !robot.cargo_ready) (void)cargo_prepare(&robot,now,true);
            else if(robot.state==AT_STATION)robot_resume(&robot,now);
            else if(!robot_start(&robot,&input))board_log("ERR START: check IDLE, calibration, line, stop input\r\n");
        }
        if(now-last_control>=10u){
            board_sample_encoders(input.encoder_delta);
            robot_step(&robot,&input,&output);board_apply(&output,&robot.p);
            board_cargo_apply(&output,robot.state);
            if(robot.marker_event)board_log("EVENT MARKER %u\r\n",robot.marker_count);
            last_control=now;board_watchdog_refresh();
        }
        console_poll(&robot,&input);board_serial_pump();
        if(now-last_log>=100u){console_telemetry(&robot,&input,&output);last_log=now;}
    }
}
void SysTick_Handler(void){HAL_IncTick();}
void HardFault_Handler(void){board_panic();}
void MemManage_Handler(void){board_panic();}
void BusFault_Handler(void){board_panic();}
void UsageFault_Handler(void){board_panic();}
void NMI_Handler(void){board_panic();}
void SVC_Handler(void){}
void DebugMon_Handler(void){}
void PendSV_Handler(void){}

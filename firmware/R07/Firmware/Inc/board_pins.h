/* Recommended MCU signal names, NOT header position numbers. H743ZIT6 LQFP144.
 * Check actual PCB routing before wiring. These pins do not initialize onboard
 * display/SD/camera/QSPI functions. Motor order: FL FR RL RR.
 */
#ifndef BOARD_PINS_H
#define BOARD_PINS_H
#define MOTOR_GPIO GPIOD
#define MOTOR_DIR_PINS {GPIO_PIN_0,GPIO_PIN_1,GPIO_PIN_2,GPIO_PIN_3,GPIO_PIN_4,GPIO_PIN_5,GPIO_PIN_6,GPIO_PIN_7}
#define STBY_GPIO GPIOE
/* D24A J4.2: ONE common STBY for both TB6612 chips. PE1 is unused.
 * Remove J4.1-J4.2 jumper. AHCT541 buffers all 13 control lines to 5 V.
 * Motor_A=FL, Motor_B=FR, Motor_C=RL, Motor_D=RR. */
#define STBY_PIN GPIO_PIN_0
#define MOTOR_PWM_PINS (GPIO_PIN_9|GPIO_PIN_11|GPIO_PIN_13|GPIO_PIN_14)
#define GRAY_GPIO GPIOE
#define GRAY_ADDR_PINS {GPIO_PIN_4,GPIO_PIN_5,GPIO_PIN_6}
#define GRAY_OUT_PIN GPIO_PIN_7
#define BUTTON_GPIO GPIOE
#define STOP_PIN GPIO_PIN_2
#define START_PIN GPIO_PIN_3
/* Timer pins are initialized in board.c together with their AF numbers.
 * TIM2: PA0 PA1; TIM3: PA6 PA7; TIM4: PB6 PB7; TIM8: PC6 PC7.
 * TIM1 PWM: PE9 PE11 PE13 PE14. Debug USART3: PD8 PD9.
 */
#endif

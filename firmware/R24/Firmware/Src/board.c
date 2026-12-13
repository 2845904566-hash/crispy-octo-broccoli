#include "board.h"
#include "board_pins.h"
#include "calibration.h"
#include "d24a.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
static TIM_HandleTypeDef pwm,encoder[4];
static UART_HandleTypeDef uart;
static IWDG_HandleTypeDef watchdog;
static const uint16_t dir_pins[8]=MOTOR_DIR_PINS;
static const uint16_t addr_pins[3]=GRAY_ADDR_PINS;
static const uint32_t channels[4]={TIM_CHANNEL_1,TIM_CHANNEL_2,TIM_CHANNEL_3,TIM_CHANNEL_4};
static uint16_t previous[4];static int32_t totals[4];
static int8_t last_sign[4];
static volatile uint8_t rx[256];static volatile uint16_t rx_write,rx_read;
static volatile bool rx_overflow;
static uint8_t tx[4096];static uint16_t tx_write,tx_read;
static uint8_t gray_raw,scan_raw,scan_index;
static uint32_t gray_frame,gray_ms,scan_ms;
static void check(HAL_StatusTypeDef status){if(status!=HAL_OK)board_panic();}
static void chassis_off(void) {
    /* Direct registers also work from fault handlers without HAL ticks. */
    GPIOE->BSRR=(uint32_t)STBY_PIN<<16;
    TIM1->CCR1=0;TIM1->CCR2=0;TIM1->CCR3=0;TIM1->CCR4=0;
    TIM1->EGR=TIM_EGR_UG;
    GPIOD->BSRR=0xffu<<16;
}
void board_emergency_off(void) {
    chassis_off();
    TIM16->CCR1=0; TIM17->CCR1=0;
    GPIOG->BSRR=0x3c00u<<16;
    TIM12->CCER=0;
}
void board_panic(void){board_emergency_off();__disable_irq();for(;;){__NOP();}}
static void gpio(GPIO_TypeDef *port,uint32_t pins,uint32_t mode,uint32_t pull,uint32_t af) {
    GPIO_InitTypeDef g={0};g.Pin=pins;g.Mode=mode;g.Pull=pull;
    g.Speed=GPIO_SPEED_FREQ_LOW;g.Alternate=af;HAL_GPIO_Init(port,&g);
}
static void clock_init(void) {
    /* HSI avoids guessing the product board's external crystal frequency.
       Startup ExitRun0Mode() uses USE_PWR_LDO_SUPPLY, per H743 LDO hardware. */
    RCC_OscInitTypeDef o={0};RCC_ClkInitTypeDef c={0};
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);
    while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)){}
    o.OscillatorType=RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_LSI;
    o.HSIState=RCC_HSI_DIV1;o.HSICalibrationValue=RCC_HSICALIBRATION_DEFAULT;
    o.LSIState=RCC_LSI_ON;o.PLL.PLLState=RCC_PLL_NONE;check(HAL_RCC_OscConfig(&o));
    c.ClockType=RCC_CLOCKTYPE_SYSCLK|RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_D1PCLK1|
                RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2|RCC_CLOCKTYPE_D3PCLK1;
    c.SYSCLKSource=RCC_SYSCLKSOURCE_HSI;c.SYSCLKDivider=RCC_SYSCLK_DIV1;
    c.AHBCLKDivider=RCC_HCLK_DIV1;c.APB3CLKDivider=RCC_APB3_DIV1;
    c.APB1CLKDivider=RCC_APB1_DIV1;c.APB2CLKDivider=RCC_APB2_DIV1;c.APB4CLKDivider=RCC_APB4_DIV1;
    check(HAL_RCC_ClockConfig(&c,FLASH_LATENCY_2));
}
static void encoder_init(TIM_HandleTypeDef *t,TIM_TypeDef *instance) {
    TIM_Encoder_InitTypeDef e={0};t->Instance=instance;
    t->Init.Prescaler=0;t->Init.CounterMode=TIM_COUNTERMODE_UP;t->Init.Period=65535;
    t->Init.ClockDivision=TIM_CLOCKDIVISION_DIV1;t->Init.AutoReloadPreload=TIM_AUTORELOAD_PRELOAD_DISABLE;
    e.EncoderMode=TIM_ENCODERMODE_TI12;e.IC1Polarity=TIM_ICPOLARITY_RISING;
    e.IC1Selection=TIM_ICSELECTION_DIRECTTI;e.IC1Prescaler=TIM_ICPSC_DIV1;e.IC1Filter=6;
    e.IC2Polarity=TIM_ICPOLARITY_RISING;e.IC2Selection=TIM_ICSELECTION_DIRECTTI;
    e.IC2Prescaler=TIM_ICPSC_DIV1;e.IC2Filter=6;
    check(HAL_TIM_Encoder_Init(t,&e));check(HAL_TIM_Encoder_Start(t,TIM_CHANNEL_ALL));
}
static void gray_select(unsigned index) {
    for(unsigned b=0;b<3;b++)HAL_GPIO_WritePin(GRAY_GPIO,addr_pins[b],
        (index&(1u<<b))?GPIO_PIN_SET:GPIO_PIN_RESET);
}
static void actuator_timer(TIM_HandleTypeDef *timer,TIM_TypeDef *instance,uint32_t period,
                           uint32_t channel_count) {
    timer->Instance=instance;
    timer->Init.Prescaler=63; /* 64 MHz / 64 = 1 us */
    timer->Init.CounterMode=TIM_COUNTERMODE_UP;
    timer->Init.Period=period-1;
    TIM_OC_InitTypeDef oc={0};
    oc.OCMode=TIM_OCMODE_PWM1;
    oc.OCPolarity=TIM_OCPOLARITY_HIGH;
    check(HAL_TIM_PWM_Init(timer));
    for(unsigned i=0;i<channel_count;i++) {
        check(HAL_TIM_PWM_ConfigChannel(timer,&oc,channels[i]));
        check(HAL_TIM_PWM_Start(timer,channels[i]));
    }
}
static void actuator_init(void) {
    static TIM_HandleTypeDef left,right,gates;
    __HAL_RCC_GPIOG_CLK_ENABLE();
    __HAL_RCC_TIM12_CLK_ENABLE(); __HAL_RCC_TIM16_CLK_ENABLE(); __HAL_RCC_TIM17_CLK_ENABLE();
    GPIOG->BSRR=0x3c00u<<16;
    gpio(GPIOG,0x3c00u,GPIO_MODE_OUTPUT_PP,GPIO_PULLDOWN,0);
    actuator_timer(&left,TIM16,1000u,1);
    actuator_timer(&right,TIM17,1000u,1);
    actuator_timer(&gates,TIM12,20000u,2);
    gpio(GPIOB,GPIO_PIN_8,GPIO_MODE_AF_PP,GPIO_PULLDOWN,GPIO_AF1_TIM16);
    gpio(GPIOB,GPIO_PIN_9,GPIO_MODE_AF_PP,GPIO_PULLDOWN,GPIO_AF1_TIM17);
    gpio(GPIOB,GPIO_PIN_14|GPIO_PIN_15,GPIO_MODE_AF_PP,GPIO_PULLDOWN,GPIO_AF2_TIM12);
}
void board_cargo_apply(const RobotOutput *out,RobotState state) {
    if (state==FAULT || board_estop()) {board_emergency_off();return;}
    /* Confirmed physical mapping: OUT1/2 = right rod, OUT3/4 = left rod. */
    int left=out->tt_left, right=out->tt_right;
    uint32_t set=0;
    if(left>0) set|=GPIO_PIN_12;
    if(left<0) set|=GPIO_PIN_13;
    if(right>0) set|=GPIO_PIN_10;
    if(right<0) set|=GPIO_PIN_11;
    GPIOG->BSRR=((0x3c00u & ~set)<<16)|set;
    TIM16->CCR1=right ? PUSH_DUTY_PERCENT*10u : 0;
    TIM17->CCR1=left ? PUSH_DUTY_PERCENT*10u : 0;
    /* A stopped timed servo gets no pulses, including in standby and at boot.
       A fresh run latches both CCR preloads before enabling either channel.
       Stopping either channel must not restart the other PWM period. */
    /* PB14/CH1 is the physical RIGHT gate. PB15/CH2 is LEFT. */
    uint32_t mask=(out->right_us ? TIM_CCER_CC1E : 0u) |
                  (out->left_us ? TIM_CCER_CC2E : 0u);
    if(state!=CARGO_ACTIVE || !mask) {TIM12->CCER=0;return;}
    TIM12->CCR1=out->right_us;
    TIM12->CCR2=out->left_us;
    if(!TIM12->CCER) TIM12->EGR=TIM_EGR_UG;
    TIM12->CCER=mask;
}
void board_init(void) {
    HAL_Init();clock_init();
    __HAL_RCC_GPIOA_CLK_ENABLE();__HAL_RCC_GPIOB_CLK_ENABLE();__HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();__HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_TIM1_CLK_ENABLE();__HAL_RCC_TIM2_CLK_ENABLE();__HAL_RCC_TIM3_CLK_ENABLE();
    __HAL_RCC_TIM4_CLK_ENABLE();__HAL_RCC_TIM8_CLK_ENABLE();__HAL_RCC_USART3_CLK_ENABLE();
    actuator_init();
    board_emergency_off();
    gpio(MOTOR_GPIO,0xff,GPIO_MODE_OUTPUT_PP,GPIO_PULLDOWN,0);
    gpio(STBY_GPIO,STBY_PIN,GPIO_MODE_OUTPUT_PP,GPIO_PULLDOWN,0);
    gpio(GRAY_GPIO,GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_6,GPIO_MODE_OUTPUT_PP,GPIO_NOPULL,0);
    /* An open PE7 reads as the inactive (white) level during power-on. */
    gpio(GRAY_GPIO,GRAY_OUT_PIN,GPIO_MODE_INPUT,CAL_GRAY_BLACK_LEVEL?GPIO_PULLDOWN:GPIO_PULLUP,0);
    gpio(BUTTON_GPIO,STOP_PIN|START_PIN,GPIO_MODE_INPUT,GPIO_PULLUP,0);
    gpio(GPIOA,GPIO_PIN_0|GPIO_PIN_1,GPIO_MODE_AF_PP,GPIO_PULLUP,GPIO_AF1_TIM2);
    gpio(GPIOA,GPIO_PIN_6|GPIO_PIN_7,GPIO_MODE_AF_PP,GPIO_PULLUP,GPIO_AF2_TIM3);
    gpio(GPIOB,GPIO_PIN_6|GPIO_PIN_7,GPIO_MODE_AF_PP,GPIO_PULLUP,GPIO_AF2_TIM4);
    gpio(GPIOC,GPIO_PIN_6|GPIO_PIN_7,GPIO_MODE_AF_PP,GPIO_PULLUP,GPIO_AF3_TIM8);
    gpio(GPIOE,MOTOR_PWM_PINS,GPIO_MODE_AF_PP,GPIO_NOPULL,GPIO_AF1_TIM1);
    gpio(GPIOD,GPIO_PIN_8|GPIO_PIN_9,GPIO_MODE_AF_PP,GPIO_PULLUP,GPIO_AF7_USART3);
    encoder_init(&encoder[FL],TIM2);encoder_init(&encoder[FR],TIM3);
    encoder_init(&encoder[RL],TIM4);encoder_init(&encoder[RR],TIM8);
    pwm.Instance=TIM1;pwm.Init.Prescaler=0;pwm.Init.CounterMode=TIM_COUNTERMODE_UP;
    pwm.Init.Period=3199; /* 64 MHz / (3199+1) = 20 kHz. APB2 prescaler = 1. */
    pwm.Init.ClockDivision=TIM_CLOCKDIVISION_DIV1;pwm.Init.RepetitionCounter=0;
    pwm.Init.AutoReloadPreload=TIM_AUTORELOAD_PRELOAD_DISABLE;check(HAL_TIM_PWM_Init(&pwm));
    TIM_OC_InitTypeDef oc={0};oc.OCMode=TIM_OCMODE_PWM1;oc.OCPolarity=TIM_OCPOLARITY_HIGH;
    oc.OCNPolarity=TIM_OCNPOLARITY_HIGH;oc.OCFastMode=TIM_OCFAST_DISABLE;
    for(unsigned i=0;i<4;i++){check(HAL_TIM_PWM_ConfigChannel(&pwm,&oc,channels[i]));check(HAL_TIM_PWM_Start(&pwm,channels[i]));}
    uart.Instance=USART3;uart.Init.BaudRate=115200;uart.Init.WordLength=UART_WORDLENGTH_8B;
    uart.Init.StopBits=UART_STOPBITS_1;uart.Init.Parity=UART_PARITY_NONE;
    uart.Init.Mode=UART_MODE_TX_RX;uart.Init.HwFlowCtl=UART_HWCONTROL_NONE;
    uart.Init.OverSampling=UART_OVERSAMPLING_16;uart.Init.OneBitSampling=UART_ONE_BIT_SAMPLE_DISABLE;
    uart.Init.ClockPrescaler=UART_PRESCALER_DIV1;check(HAL_UART_Init(&uart));
    check(HAL_UARTEx_DisableFifoMode(&uart));
    HAL_NVIC_SetPriority(USART3_IRQn,5,0);HAL_NVIC_EnableIRQ(USART3_IRQn);
    __HAL_UART_ENABLE_IT(&uart,UART_IT_RXNE);
    watchdog.Instance=IWDG1;watchdog.Init.Prescaler=IWDG_PRESCALER_32;
    watchdog.Init.Reload=249;watchdog.Init.Window=IWDG_WINDOW_DISABLE;check(HAL_IWDG_Init(&watchdog));
    __HAL_DBGMCU_FREEZE_IWDG1(); /* Unplug all four motor sockets before debug pauses; keep logic powered. */
    gray_select(0);scan_ms=HAL_GetTick();
    board_emergency_off();
}
void board_apply(const RobotOutput *out,const Params *p) {
    if(board_estop()){board_emergency_off();memset(last_sign,0,sizeof(last_sign));return;}
    D24APlan plan;
    if(!d24a_plan(out,p,last_sign,&plan)||!plan.stby){chassis_off();return;}
    /* One common enable: disable both chips while changing direction/compare.
     * Force preload transfer BEFORE re-enable, so a previous 100% coast compare
     * cannot momentarily energize the newly selected direction at full duty. */
    HAL_GPIO_WritePin(STBY_GPIO,STBY_PIN,GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MOTOR_GPIO,0xff,GPIO_PIN_RESET);
    for(unsigned i=0;i<WHEELS;i++) {
        if(plan.in1[i])HAL_GPIO_WritePin(MOTOR_GPIO,dir_pins[2*i],GPIO_PIN_SET);
        if(plan.in2[i])HAL_GPIO_WritePin(MOTOR_GPIO,dir_pins[2*i+1],GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(&pwm,channels[i],plan.pwm[i]);
    }
    TIM1->EGR=TIM_EGR_UG;
    __DSB();
    if(board_estop()){board_emergency_off();memset(last_sign,0,sizeof(last_sign));return;}
    HAL_GPIO_WritePin(STBY_GPIO,STBY_PIN,GPIO_PIN_SET);
}
void board_sample_encoders(int32_t delta[4]) {
    for(unsigned i=0;i<4;i++){
        uint16_t c=(uint16_t)__HAL_TIM_GET_COUNTER(&encoder[i]);
        delta[i]=encoder_delta16(c,previous[i]);previous[i]=c;totals[i]+=delta[i];
    }
}
int32_t board_counts(unsigned i){return i<4?totals[i]:0;}
void board_zero_counts(void){memset(totals,0,sizeof(totals));}
void board_gray_tick(uint32_t now) {
    uint32_t gap=now-scan_ms;if(gap==0)return;
    scan_ms=now;
    if(gap>2u){scan_index=0;scan_raw=0;gray_select(0);return;}
    if(HAL_GPIO_ReadPin(GRAY_GPIO,GRAY_OUT_PIN)==GPIO_PIN_SET)scan_raw|=(uint8_t)(1u<<scan_index);
    else scan_raw&=(uint8_t)~(1u<<scan_index);
    scan_index++;
    if(scan_index==8){gray_raw=scan_raw;gray_ms=now;gray_frame++;scan_index=0;scan_raw=0;}
    gray_select(scan_index);
}
void board_gray_input(RobotInput *in,const Params *p) {
    in->ir_mask=0; /* distance-based parking; optional IR hardware unused */
    uint8_t black=p->gray_black_level?gray_raw:(uint8_t)~gray_raw;
    if(p->gray_reverse){uint8_t rev=0;for(unsigned i=0;i<8;i++)if(black&(1u<<i))rev|=(uint8_t)(1u<<(7-i));black=rev;}
    in->black_mask=gray_frame?black:0;in->gray_frame=gray_frame;in->gray_ms=gray_frame?gray_ms:0;
}
bool board_estop(void){return HAL_GPIO_ReadPin(BUTTON_GPIO,STOP_PIN)==GPIO_PIN_RESET;}
bool board_start_event(uint32_t now) {
    static bool old=false,latched=false;static uint32_t changed;
    bool pressed=HAL_GPIO_ReadPin(BUTTON_GPIO,START_PIN)==GPIO_PIN_RESET;
    if(pressed!=old){old=pressed;changed=now;}
    if(!pressed)latched=false;
    if(pressed&&!latched&&now-changed>=40u){latched=true;return true;}return false;
}
void board_watchdog_refresh(void){HAL_IWDG_Refresh(&watchdog);}
void USART3_IRQHandler(void) {
    uint32_t status=USART3->ISR;
    if(status&(USART_ISR_ORE|USART_ISR_FE|USART_ISR_NE)){
        USART3->ICR=USART_ICR_ORECF|USART_ICR_FECF|USART_ICR_NECF;rx_overflow=true;
    }
    if(status&USART_ISR_RXNE_RXFNE){
        uint8_t c=(uint8_t)USART3->RDR;uint16_t next=(uint16_t)((rx_write+1u)&255u);
        if(next==rx_read)rx_overflow=true;else{rx[rx_write]=c;rx_write=next;}
    }
}
int board_serial_get(void){if(rx_read==rx_write)return -1;int c=rx[rx_read];rx_read=(uint16_t)((rx_read+1u)&255u);return c;}
bool board_serial_overrun(void){
    uint32_t irq=__get_PRIMASK();__disable_irq();
    bool v=rx_overflow;rx_overflow=false;
    __set_PRIMASK(irq);return v;
}
void board_serial_pump(void) {
    for(unsigned n=0;n<32&&tx_read!=tx_write;n++){
        if(!(USART3->ISR&USART_ISR_TXE_TXFNF))break;
        USART3->TDR=tx[tx_read];tx_read=(uint16_t)((tx_read+1u)&4095u);
    }
}
void board_log(const char *fmt,...) {
    char text[512];va_list ap;va_start(ap,fmt);int n=vsnprintf(text,sizeof(text),fmt,ap);va_end(ap);
    if(n<=0)return;
    unsigned len=(unsigned)n;if(len>=sizeof(text))len=sizeof(text)-1;
    unsigned space=(unsigned)((tx_read-tx_write-1u)&4095u);if(len>space)return;
    for(unsigned i=0;i<len;i++){tx[tx_write]=(uint8_t)text[i];tx_write=(uint16_t)((tx_write+1u)&4095u);}
}
